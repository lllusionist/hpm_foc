#include "adc.h"
/* adc.c 是 inner 层硬件驱动, 不引用 foc.h (outer 应用层).
 * 三相电流原始码值通过回调传给上层, 保持分层清洁. */

#define ADC_IRQ IRQn_ADC0
#define ADC_TRIG_CH ADC16_CONFIG_TRG0A
#define ADC_TRIG_LEN (3U)

#define ADC_CH_IA (0U)	 /* PF27 */
#define ADC_CH_IB (1U)	 /* PF26 */
#define ADC_CH_IC (2U)	 /* PF21 */
#define ADC_CH_IBUS (3U) /* PF20 */

/* 缩短采样保持时间，降低开关沿干扰。 */
#define ADC_SAMPLE_CYCLE (10U)
#define ADC_PMT_ERROR_MASK \
	(ADC16_INT_STS_AHB_ERR_MASK | ADC16_INT_STS_DMA_FIFO_FULL_MASK | \
	 ADC16_INT_STS_TRIG_SW_CFLCT_MASK | ADC16_INT_STS_TRIG_HW_CFLCT_MASK)

static const uint8_t adc_ch_tab[ADC_TRIG_LEN] = {ADC_CH_IA, ADC_CH_IB,
						 ADC_CH_IC};

static adc_callback_t adc_callback;
static volatile uint32_t current_snapshot_seq;
static volatile uint16_t current_snapshot[ADC_TRIG_LEN];
static volatile uint32_t s_adc_current_frames;
static volatile uint32_t s_adc_current_missed;

ATTR_PLACE_AT_NONCACHEABLE_BSS_WITH_ALIGNMENT(ADC_SOC_DMA_ADDR_ALIGNMENT)
static volatile adc16_pmt_dma_data_t
    adc_dma_buf[ADC_SOC_PMT_MAX_DMA_BUFF_LEN_IN_4BYTES];
static volatile uint32_t bad_current_frames;

bool adc_current_snapshot(uint16_t *ia, uint16_t *ib, uint16_t *ic)
{
	for (;;) {
		uint32_t before = current_snapshot_seq;
		if (before & 1U)
			continue;
		__asm volatile("fence r, rw" ::: "memory");
		*ia = current_snapshot[0];
		*ib = current_snapshot[1];
		*ic = current_snapshot[2];
		__asm volatile("fence r, rw" ::: "memory");
		uint32_t after = current_snapshot_seq;
		if (before == after && !(after & 1U))
			return s_adc_current_frames != 0U;
	}
}

void adc_init(void)
{
	adc16_config_t cfg;
	adc16_channel_config_t ch_cfg;
	adc16_pmt_config_t pmt_cfg = {0};
	trgm_output_t trgm_cfg;

	clock_add_to_group(clock_adc0, 0);

	/* ADC 时钟为 AHB0 / 4，即 50 MHz。 */
	clock_set_adc_source(clock_adc0, clk_adc_src_ahb0);

	adc16_get_default_config(&cfg);

	cfg.res = adc16_res_16_bits;		    /* 分辨率 16 位 */
	cfg.conv_mode = adc16_conv_mode_preemption; /* 工作模式: 抢占(PMT) */
	cfg.adc_clk_div = adc16_clock_divider_4; /* ADC 时钟 = 源/4 = 50MHz */
	cfg.sel_sync_ahb = true; /* ADC 时钟来自 AHB(与上面 ahb0 对应) */
	cfg.adc_ahb_en = true;	 /* 打开 ADC 内置 DMA */

	adc16_init(HPM_ADC0, &cfg);

	adc16_get_channel_default_config(&ch_cfg);

	ch_cfg.sample_cycle = ADC_SAMPLE_CYCLE;
	for (uint8_t i = 0; i < ADC_TRIG_LEN; i++) {
		ch_cfg.ch = adc_ch_tab[i];
		adc16_init_channel(HPM_ADC0, &ch_cfg);
	}

	pmt_cfg.trig_ch = ADC_TRIG_CH;	 /* 用哪个触发源(TRG0A) */
	pmt_cfg.trig_len = ADC_TRIG_LEN; /* 队列长度 */
	for (uint8_t i = 0; i < ADC_TRIG_LEN; i++) {
		pmt_cfg.adc_ch[i] = adc_ch_tab[i]; /* 第 i 个位置转哪个通道 */
		pmt_cfg.inten[i] = false;	   /* 该通道转完是否产生中断 */
	}

	pmt_cfg.inten[ADC_TRIG_LEN - 1U] = true;

	adc16_set_pmt_config(HPM_ADC0, &pmt_cfg);
	adc16_init_pmt_dma(HPM_ADC0, (uint32_t)adc_dma_buf);
	adc16_enable_pmt_queue(HPM_ADC0, ADC_TRIG_CH); /* 使能 TRG0A 这个队列 */

	/* 开中断 */
	adc16_enable_interrupts(HPM_ADC0, adc16_event_trig_complete);
	intc_m_enable_irq_with_priority(ADC_IRQ, 1);

	HPM_IOC->PAD[IOC_PAD_PF27].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
	HPM_IOC->PAD[IOC_PAD_PF26].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
	HPM_IOC->PAD[IOC_PAD_PF21].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
	HPM_IOC->PAD[IOC_PAD_PF20].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;

	trgm_cfg.invert = false;		   /* 不反相 */
	trgm_cfg.type = trgm_output_same_as_input; /* 直通 */
	trgm_cfg.input = HPM_TRGM0_INPUT_SRC_PWM0_TRGO_0;
	trgm_output_config(HPM_TRGM0, TRGM_TRGOCFG_ADCX_PTRGI0A, &trgm_cfg);
}

/*======================== 三相电压 / 母线电压 (ADC1) ========================*/
/* VA PF16/IN8, VB PF18/IN11, VC PF19/IN13, Vbus PF22/IN14 */
#define ADC1_CH_VA (8U)
#define ADC1_CH_VB (11U)
#define ADC1_CH_VC (13U)
#define ADC1_CH_VBUS (14U)
#define ADC1_TRIG_CH ADC16_CONFIG_TRG0B
#define ADC1_QUEUE_LEN (4U)
#define ADC1_DMA_OFFSET (ADC1_TRIG_CH * 4U)
#define ADC1_IBUS_TRIG_CH ADC16_CONFIG_TRG0C
#define ADC1_IBUS_DMA_OFFSET (ADC1_IBUS_TRIG_CH * 4U)

ATTR_PLACE_AT_NONCACHEABLE_BSS_WITH_ALIGNMENT(ADC_SOC_DMA_ADDR_ALIGNMENT)
static volatile adc16_pmt_dma_data_t
    adc1_dma_buf[ADC_SOC_PMT_MAX_DMA_BUFF_LEN_IN_4BYTES];
static volatile uint32_t bad_voltage_frames;

static const uint8_t adc1_ch_tab[ADC1_QUEUE_LEN] = {ADC1_CH_VA, ADC1_CH_VB,
						    ADC1_CH_VC, ADC1_CH_VBUS};
static const uint8_t adc1_ibus_ch_tab[1] = {ADC_CH_IBUS};

void adc1_init(void)
{
	adc16_config_t cfg;
	adc16_channel_config_t ch_cfg;
	adc16_pmt_config_t pmt_cfg = {0};
	trgm_output_t trgm_cfg;

	clock_add_to_group(clock_adc1, 0);
	clock_set_adc_source(clock_adc1, clk_adc_src_ahb0);

	adc16_get_default_config(&cfg);
	cfg.res = adc16_res_16_bits;
	cfg.conv_mode = adc16_conv_mode_preemption;
	cfg.adc_clk_div = adc16_clock_divider_4; /* ADC 时钟 = 源/4 = 50MHz */
	cfg.sel_sync_ahb = true;
	cfg.adc_ahb_en = true; /* 打开 ADC 内置 DMA */
	adc16_init(HPM_ADC1, &cfg);

	adc16_get_channel_default_config(&ch_cfg);
	ch_cfg.sample_cycle = ADC_SAMPLE_CYCLE;
	for (uint8_t i = 0; i < ADC1_QUEUE_LEN; i++) {
		ch_cfg.ch = adc1_ch_tab[i];
		adc16_init_channel(HPM_ADC1, &ch_cfg);
	}
	ch_cfg.ch = ADC_CH_IBUS;
	adc16_init_channel(HPM_ADC1, &ch_cfg);

	pmt_cfg.trig_ch = ADC1_TRIG_CH;
	pmt_cfg.trig_len = ADC1_QUEUE_LEN;
	for (uint8_t i = 0; i < ADC1_QUEUE_LEN; i++) {
		pmt_cfg.adc_ch[i] = adc1_ch_tab[i];
		pmt_cfg.inten[i] = (i == ADC1_QUEUE_LEN - 1U);
	}
	adc16_set_pmt_config(HPM_ADC1, &pmt_cfg);
	pmt_cfg.trig_ch = ADC1_IBUS_TRIG_CH;
	pmt_cfg.trig_len = 1U;
	pmt_cfg.adc_ch[0] = adc1_ibus_ch_tab[0];
	pmt_cfg.inten[0] = false;
	adc16_set_pmt_config(HPM_ADC1, &pmt_cfg);
	adc16_init_pmt_dma(HPM_ADC1, (uint32_t)adc1_dma_buf);
	adc16_enable_pmt_queue(HPM_ADC1, ADC1_TRIG_CH);
	adc16_enable_pmt_queue(HPM_ADC1, ADC1_IBUS_TRIG_CH);

	/* 电压采样引脚配置为模拟输入。 */
	HPM_IOC->PAD[IOC_PAD_PF16].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
	HPM_IOC->PAD[IOC_PAD_PF18].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
	HPM_IOC->PAD[IOC_PAD_PF19].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
	HPM_IOC->PAD[IOC_PAD_PF22].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;

	/* 相电压队列**不做硬件触发**, 由电流环 ISR 隔拍软件触发一次
	 * (adc1_request_voltages)。
	 *
	 * 为什么放弃 PWM 同步硬件触发: ADC1 队列 4 路比 ADC0 的 3 路慢,
	 * ADC0 ISR 触发时 ADC1 要么没转完、要么下一帧刚开始写同一块 DMA
	 * 缓冲, 元数据校验永远不过 -> 快照卡在旧值 (实测三相电压恒定、
	 * std 仅 0.2V)。也试过给 ADC1 开独立完成中断, 但 20 kHz 下两个
	 * ISR 串行执行顶爆 50µs 预算, 一使能就 FOC_FAULT_ADC。
	 *
	 * 折中: 触发后隔一拍 (50µs) 再读 —— 此时整帧早已写完, 而下一次
	 * 触发在 100µs 之后, DMA 缓冲绝对静止, 帧一定完整。
	 * 代价: 电压比电流滞后 1 拍 (50µs ≈ 2° 电角度), 观测器可接受。 */
	(void)trgm_cfg;
}

bool adc1_read_ibus(uint16_t *ibus)
{
	volatile adc16_pmt_dma_data_t *sample =
	    &adc1_dma_buf[ADC1_IBUS_DMA_OFFSET];
	const uint32_t error_mask = ADC16_INT_STS_TRIG_SW_CFLCT_MASK |
				    ADC16_INT_STS_AHB_ERR_MASK |
				    ADC16_INT_STS_DMA_FIFO_FULL_MASK;

	adc16_clear_status_flags(HPM_ADC1, error_mask);
	/* 该队列未开完成中断，以 DMA 通道字段标记采样就绪。 */
	sample->adc_ch = 0x1FU;
	adc16_trigger_pmt_by_sw(HPM_ADC1, ADC1_IBUS_TRIG_CH);
	for (uint32_t i = 0; i < 4000U; i++) {
		uint32_t st = adc16_get_status_flags(HPM_ADC1);
		if (st & error_mask) {
			adc16_clear_status_flags(HPM_ADC1, st & error_mask);
			return false;
		}
		if (sample->adc_ch == ADC_CH_IBUS &&
		    sample->trig_ch == ADC1_IBUS_TRIG_CH &&
		    sample->seq_num == 0U) {
			*ibus = sample->result;
			return true;
		}
	}
	return false;
}

/* 软件触发一次相电压/母线转换 (由电流环 ISR 每 2 拍调用一次).
 * 触发后要隔一拍再读: 见 adc1_init 里关于时序的说明。 */
void adc1_request_voltages(void)
{
	adc16_trigger_pmt_by_sw(HPM_ADC1, ADC1_TRIG_CH);
}

/* 读"最新一帧"相电压/母线.
 *
 *   - 队列由 adc1_request_voltages() 软件触发, 不再有硬件触发在写;
 *   - 只在完成标志置位时读, 天然保证帧完整;
 *   - 返回 false 表示自上次读取以来没有新帧 (不是错误)。
 *
 * 滞后: 调用方在触发后的下一拍读取, 因此这一帧比电流旧 1 个 PWM 周期
 * (50µs, 约 2° 电角度)。
 */
bool adc1_latest_voltages(uint16_t *va, uint16_t *vb, uint16_t *vc, uint16_t *vbus)
{
	if (!(HPM_ADC1->TRG_CMPT_FLAG & (1U << ADC1_TRIG_CH)))
		return false;
	for (uint8_t ch = 0; ch < ADC1_QUEUE_LEN; ch++) {
		volatile adc16_pmt_dma_data_t *sample =
		    &adc1_dma_buf[ADC1_DMA_OFFSET + ch];

		if (sample->trig_ch != ADC1_TRIG_CH ||
		    sample->seq_num != ch ||
		    sample->adc_ch != adc1_ch_tab[ch]) {
			/* 清标志让下一次触发重新来; 不清会死锁 */
			HPM_ADC1->TRG_CMPT_FLAG = (1U << ADC1_TRIG_CH);
			bad_voltage_frames++;
			return false;
		}
	}
	*va = adc1_dma_buf[ADC1_DMA_OFFSET].result;
	*vb = adc1_dma_buf[ADC1_DMA_OFFSET + 1U].result;
	*vc = adc1_dma_buf[ADC1_DMA_OFFSET + 2U].result;
	*vbus = adc1_dma_buf[ADC1_DMA_OFFSET + 3U].result;
	HPM_ADC1->TRG_CMPT_FLAG = (1U << ADC1_TRIG_CH);
	return true;
}

/* 软触发 ADC1 抢占队列, 只接受完整帧.
 *
 * ⚠️ 运行时禁止调用: TRG0B 已由 PWM0_TRGO_0 以 20kHz 硬件触发 (PWM 计数器
 * 在 pwm_init() 里就已启动, 失能只是强制输出无效电平, 计数器/TRGO 不停)。
 * 软件触发同一队列会抢 DMA 缓冲和 TRG_CMPT_FLAG, 触发 TRIG_SW/HW_CFLCT,
 * 并让 ISR 读到撕裂帧。仅保留给离线/出厂诊断 (须先断开硬件触发)。
 * 上电中点标定与 1kHz 电压换算都只读 ISR 发布的快照, 不调用本函数。 */
bool adc1_read_all(uint16_t *va, uint16_t *vb, uint16_t *vc, uint16_t *vbus)
{
	for (uint8_t i = 0; i < ADC1_QUEUE_LEN; i++)
		adc1_dma_buf[ADC1_DMA_OFFSET + i].adc_ch = 0x1FU;
	HPM_ADC1->TRG_CMPT_FLAG = (1U << ADC1_TRIG_CH);
	adc16_clear_status_flags(HPM_ADC1, adc16_get_status_flags(HPM_ADC1));

	adc16_trigger_pmt_by_sw(HPM_ADC1, ADC1_TRIG_CH);

	for (uint32_t i = 0; i < 4000U; i++) {
		uint32_t st = adc16_get_status_flags(HPM_ADC1);
		if (st & ADC_PMT_ERROR_MASK) {
			adc16_clear_status_flags(HPM_ADC1, st);
			break;
		}
		if (HPM_ADC1->TRG_CMPT_FLAG & (1U << ADC1_TRIG_CH)) {
			bool valid = true;
			for (uint8_t ch = 0; ch < ADC1_QUEUE_LEN; ch++) {
				volatile adc16_pmt_dma_data_t *sample =
				    &adc1_dma_buf[ADC1_DMA_OFFSET + ch];
				valid = valid &&
					sample->trig_ch == ADC1_TRIG_CH &&
					sample->seq_num == ch &&
					sample->adc_ch == adc1_ch_tab[ch];
			}
			if (valid) {
				*va = adc1_dma_buf[ADC1_DMA_OFFSET].result;
				*vb = adc1_dma_buf[ADC1_DMA_OFFSET + 1U].result;
				*vc = adc1_dma_buf[ADC1_DMA_OFFSET + 2U].result;
				*vbus =
				    adc1_dma_buf[ADC1_DMA_OFFSET + 3U].result;
				HPM_ADC1->TRG_CMPT_FLAG = (1U << ADC1_TRIG_CH);
				adc16_clear_status_flags(
				    HPM_ADC1, adc16_get_status_flags(HPM_ADC1));
				return true;
			}
			break;
		}
	}

	bad_voltage_frames++;
	return false;
}

void adc_callback_set(adc_callback_t sink)
{
	adc_callback = sink;
}

SDK_DECLARE_EXT_ISR_M(ADC_IRQ, isr_adc)
void isr_adc(void)
{
	uint32_t st = adc16_get_status_flags(HPM_ADC0);
	uint32_t complete = HPM_ADC0->TRG_CMPT_FLAG;
	adc16_clear_status_flags(HPM_ADC0, st);
	if (complete & (1U << ADC_TRIG_CH))
		HPM_ADC0->TRG_CMPT_FLAG = (1U << ADC_TRIG_CH);

	if (ADC16_INT_STS_TRIG_CMPT_GET(st)) {
		bool valid = !(st & ADC_PMT_ERROR_MASK) &&
			     (complete & (1U << ADC_TRIG_CH));
		for (uint8_t i = 0; i < ADC_TRIG_LEN; i++) {
			valid = valid &&
				adc_dma_buf[i].trig_ch == ADC_TRIG_CH &&
				adc_dma_buf[i].seq_num == i &&
				adc_dma_buf[i].adc_ch == adc_ch_tab[i];
		}
		if (!valid) {
			bad_current_frames++;
			s_adc_current_missed++;
			return;
		}

		uint16_t ia = adc_dma_buf[0].result;
		uint16_t ib = adc_dma_buf[1].result;
		uint16_t ic = adc_dma_buf[2].result;

		/* 双缓冲快照供任务层安全读取 (seqlock) */
		current_snapshot_seq++;
		__asm volatile("fence rw, w" ::: "memory");
		current_snapshot[0] = ia;
		current_snapshot[1] = ib;
		current_snapshot[2] = ic;
		__asm volatile("fence rw, w" ::: "memory");
		current_snapshot_seq++;

		s_adc_current_frames++;
		s_adc_current_missed = 0U;

		/* 把原始码值传给上层回调; adc.c 不再依赖 foc.h */
		if (adc_callback)
			adc_callback(ia, ib, ic);
	}
}

uint32_t adc_current_frames(void)  { return s_adc_current_frames; }
uint32_t adc_current_missed(void)  { return s_adc_current_missed; }
