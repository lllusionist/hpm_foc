import pathlib
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[1]
ADC = (ROOT / "core/inner/src/adc.c").read_text(encoding="utf-8")
FOC = (ROOT / "core/outer/src/foc.c").read_text(encoding="utf-8")
TASK = (ROOT / "core/outer/src/foc_task.c").read_text(encoding="utf-8")
CAL = (ROOT / "core/outer/src/foc_cal.c").read_text(encoding="utf-8")
USB = (ROOT / "core/outer/src/usb_driver.c").read_text(encoding="utf-8")
CTRL = (ROOT / "core/outer/src/foc_ctrl.c").read_text(encoding="utf-8")
SL = (ROOT / "core/outer/src/sensorless.c").read_text(encoding="utf-8")
FOC_H = (ROOT / "core/outer/inc/foc.h").read_text(encoding="utf-8")
VOFA = (ROOT / "core/outer/src/vofa.c").read_text(encoding="utf-8")
ENCODER = (ROOT / "core/outer/src/encoder.c").read_text(encoding="utf-8")
USB_H = (ROOT / "core/outer/inc/usb_driver.h").read_text(encoding="utf-8")


class AdcContractTests(unittest.TestCase):
    def test_dma_layout_and_trigger_isolation(self):
        self.assertRegex(ADC, r"ADC1_TRIG_CH\s+ADC16_CONFIG_TRG0B")
        self.assertEqual(ADC.count("[ADC_SOC_PMT_MAX_DMA_BUFF_LEN_IN_4BYTES]"), 2)
        self.assertEqual(ADC.count("ATTR_PLACE_AT_NONCACHEABLE_BSS_WITH_ALIGNMENT"), 2)
        self.assertIn("ADC1_TRIG_CH * 4U", ADC)

    def test_both_frames_are_validated(self):
        self.assertIn("TRG_CMPT_FLAG", ADC)
        self.assertIn(".seq_num", ADC)
        self.assertIn(".trig_ch", ADC)
        self.assertIn(".adc_ch", ADC)
        self.assertIn("bad_current_frames", ADC)
        self.assertIn("ADC16_INT_STS_AHB_ERR_MASK", ADC)
        self.assertIn("ADC16_INT_STS_DMA_FIFO_FULL_MASK", ADC)
        self.assertNotIn("sample->cycle_bit", ADC)

    def test_ibus_uses_isolated_low_rate_queue(self):
        self.assertRegex(ADC, r"#define ADC_TRIG_LEN \(3U\)")
        self.assertRegex(ADC, r"#define ADC1_IBUS_TRIG_CH ADC16_CONFIG_TRG0C")
        self.assertIn("adc1_read_ibus", ADC)
        self.assertIn("ADC1_IBUS_DMA_OFFSET", ADC)
        self.assertIn("adc1_ibus_ch_tab", ADC)
        self.assertIn("HPM_ADC0->TRG_CMPT_FLAG = (1U << ADC_TRIG_CH)", ADC)
        self.assertNotIn("HPM_ADC0->TRG_CMPT_FLAG = complete", ADC)
        # 0C 无 INTEN，TRG_CMPT_FLAG 不置位，必须靠 DMA 元数据判断完成
        self.assertIn("sample->adc_ch == ADC_CH_IBUS", ADC)
        self.assertIn("sample->trig_ch == ADC1_IBUS_TRIG_CH", ADC)
        self.assertNotIn("adc16_trigger_pmt_by_sw(HPM_ADC0", ADC)
        self.assertIn("FOC.Ibus = ibus_raw", FOC)
        self.assertIn("FOC.Ibus_midpoint", FOC)
        self.assertIn("FOC_IBUS_SCALE", FOC)
        self.assertIn("d[21] = FOC.Ibus_filt", (ROOT / "core/outer/src/vofa.c").read_text(encoding="utf-8"))
        self.assertIn("FOC.adc_ibus_missed >= 3U", TASK)

    def test_bus_overcurrent_only_advances_on_a_new_current_sample(self):
        update = FOC.split("void foc_update_voltages(void)", 1)[1]
        good_ibus, _ = update.split("FOC.adc_ibus_missed++;", 1)
        self.assertIn("FOC.adc_ibus_frames++;", good_ibus)
        self.assertIn("FOC.adc_ibus_frames != last_ibus_frames", TASK)
        self.assertRegex(TASK, r"if \(new_ibus_sample && \(\+\+ibus_new_cnt >= 3U\)\)"
                               r"\s+faults \|= FOC_FAULT_IBUS_OC;")

    def test_sampling_failure_cannot_arm_or_run_indefinitely(self):
        self.assertRegex(FOC, r"bool\s+foc_adc_midpoint\s*\(")
        arm = FOC.split("void foc_arm(void)", 1)[1].split("\n}", 1)[0]
        self.assertRegex(
            arm,
            r"if \(!FOC\.adc_ready \|\| FOC\.adc_voltage_frames == 0U\)"
            r"\s*\{[^}]*return;",
        )
        self.assertIn("FOC_FAULT_ADC", TASK)
        self.assertIn("FOC.adc_current_missed", TASK)
        self.assertIn("FOC.adc_voltage_missed", TASK)
        self.assertIn("FOC.adc_voltage_missed >= 3U", TASK)
        # 帧停更判据必须基于真实时间, 否则任务补跑会误报
        self.assertIn("xTaskGetTickCount() - last_change_tick", TASK)
        self.assertNotIn("current_missed_count", TASK)
        self.assertIn("!FOC.is_armed", TASK)
        self.assertIn("if (!FOC.adc_ready)", (ROOT / "core/outer/src/foc_cal.c").read_text(encoding="utf-8"))

    def test_midpoint_only_uses_current_adc_samples(self):
        midpoint = FOC[FOC.index("bool foc_adc_midpoint") : FOC.index("void foc_update_voltages")]
        self.assertIn("adc_current_snapshot", midpoint)
        self.assertIn("adc1_read_ibus", midpoint)
        self.assertRegex(midpoint, r"times\s*<\s*16U")

    def test_raw_phase_overcurrent_precedes_all_active_pwm_paths(self):
        callback = FOC.split("void foc_adc_callback(", 1)[1]
        trip = callback.index("FOC.fault_code |= FOC_FAULT_PHASE_OC_ISR;")
        for raw, phase in (("ia_raw", "ia"), ("ib_raw", "ib"), ("ic_raw", "ic")):
            self.assertRegex(callback[:trip], rf"float {phase} = .*{raw}")
            self.assertIn(f"fabsf({phase}) > limit", callback[:trip])
        self.assertLess(trip, callback.index("FOC.Ic = ic_fix;"))
        self.assertLess(trip, callback.index("foc_current(0.0f, ref"))
        self.assertLess(trip, callback.index("foc_voltage("))
        self.assertIn("disable_bldc_pwm_output();", callback[:trip])

    def test_nfo_seed_uses_one_sample_and_parallel_validity_checks_encoder(self):
        init_path = FOC[
            FOC.index("if (!nfo_observer.initialized)"):
            FOC.index("if (!nfo_step(&nfo_observer")
        ]
        self.assertRegex(init_path, r"foc_nfo_publish\(phase, phase_vel\);\s*return;")
        self.assertIn("nfo_has_step && nfo_observer.valid", FOC)
        self.assertIn("fabsf(phase_vel) >=", FOC)
        self.assertIn("M_2PI * NFO_PLL_MIN_ELECTRICAL_HZ", FOC)
        self.assertIn("fabsf(ctrl_error) <= FOC_NFO_PHASE_MATCH_LIMIT_RAD", FOC)
        # 遥测角差必须与编码器真值比, 不能退化成"与控制角自比"的假指标;
        # 且要降频 (atan2f/remainderf 每拍算会顶爆 20kHz ISR)
        self.assertIn("wrap_pi_fast(nfo_observer.phase - encoder.phase)", FOC)
        self.assertIn("s_flux_phase_div >= 100U", FOC)
        self.assertIn("nfo_has_step = true;", FOC)

    def test_nfo_reversal_allows_only_a_phase_coherent_zero_speed_crossing(self):
        lockable = FOC[
            FOC.index("static bool foc_nfo_lockable"):
            FOC.index("static void foc_nfo_update_reversal_state")
        ]
        reversal = FOC[
            FOC.index("static void foc_nfo_update_reversal_state"):
            FOC.index("/* 角差归一化到 [-pi, pi]")
        ]

        self.assertNotIn("NFO_REVERSAL_MIN_ELECTRICAL_HZ", lockable)
        self.assertIn("NFO_PLL_MIN_ELECTRICAL_HZ", lockable)
        self.assertIn("NFO_REVERSAL_MIN_PHASE_DOT", lockable)
        self.assertLess(
            lockable.index("phase_dot < NFO_REVERSAL_MIN_PHASE_DOT"),
            lockable.index("return true;"),
        )
        self.assertLess(
            lockable.index("return true;"),
            lockable.index("NFO_PLL_MIN_ELECTRICAL_HZ"),
        )
        self.assertIn("g_nfo_reversal_active", reversal)
        self.assertIn("g_nfo_reversal_relock_ticks", reversal)
        self.assertIn("NFO_REVERSAL_RELOCK_TICKS", reversal)
        self.assertIn("NFO_REVERSAL_RELOCK_ELECTRICAL_HZ", reversal)
        self.assertRegex(
            reversal, r"foc_nfo_reversal_timeout\(bridge_target,\s*relock_hz\)",
        )
        self.assertIn("g_nfo_reversal_timeout_s", reversal)
        self.assertIn("if (g_nfo_reversal_source != 1U)", reversal)
        self.assertIn("wrap_pi_fast(g_sl.angle - encoder_phase)", reversal)
        self.assertIn("encoder_phase += g_nfo_reversal_encoder_offset;",
                      reversal)
        self.assertIn("static volatile bool g_nfo_reversal_active", FOC)
        self.assertIn("float bridge_target = Controller.vel_setpoint;", FOC)
        self.assertIn("M_2PI * pole_pairs * bridge_target", FOC)
        self.assertNotIn("SL_VELOCITY_RAMP_LIMIT_RPS_S", FOC)
        self.assertNotIn("SL_VELOCITY_RAMP_LIMIT_RPS_S", CTRL)
        self.assertNotIn("NFO_IF_CURRENT_RAMP_LIMIT_A_S", CTRL)
        self.assertIn(
            "volatile float input_velocity",
            (ROOT / "core/outer/inc/foc_ctrl.h").read_text(encoding="utf-8"),
        )
        ctrl_header = (ROOT / "core/outer/inc/foc_ctrl.h").read_text(
            encoding="utf-8")
        self.assertIn("volatile float vel_setpoint", ctrl_header)
        self.assertIn("g_nfo_reversal_active ? g_nfo_reversal_elec_vel", FOC)
        self.assertIn("ABS(CTRL_PERIOD * Config.velocity_ramp_rate)", CTRL)
        self.assertIn("nfo_reversal ? 1.0f : NFO_VEL_KP_SCALE", CTRL)

    def test_nfo_voltage_reconstruction_matches_pwm_output_polarity(self):
        # 重建电压必须走 foc_vbus_safe() (Vbus 掉到 0 时回退标称值,
        # 否则重建电压归零 -> 观测器磁链积分停住 -> NFO 失锁)
        self.assertRegex(
            FOC,
            r"nfo_pending_voltage_alpha\s*=\s*-foc_vbus_safe\(\)\s*\*",
        )
        self.assertRegex(
            FOC,
            r"nfo_pending_voltage_beta\s*=\s*-foc_vbus_safe\(\)\s*\*",
        )

    def test_nfo_voltage_uses_pwm_duty_before_deadtime_compensation(self):
        current_loop = FOC[
            FOC.index("static void foc_current("):
            FOC.index("FOC.Iq = i_q;")
        ]
        self.assertRegex(
            current_loop,
            r"float nfo_duty_a = CLAMP\(dtc_a, 0\.0f, 0\.96f\);"
            r"[\s\S]*?dtc_a -= dt_comp \* ca;"
            r"[\s\S]*?nfo_pending_voltage_alpha = -foc_vbus_safe\(\)"
            r"\s*\*\s*\(2\.0f \* nfo_duty_a - nfo_duty_b - nfo_duty_c\)",
        )

    def test_nfo_current_sample_uses_the_completed_pwm_interval(self):
        current_loop = FOC.split("static void foc_current(", 1)[1]
        for axis, input_name in (("alpha", "obs_va"), ("beta", "obs_vb")):
            use = current_loop.index(f"float {input_name} = nfo_applied_voltage_{axis};")
            promote = current_loop.index(
                f"nfo_applied_voltage_{axis} = nfo_pending_voltage_{axis};")
            queue = current_loop.index(f"nfo_pending_voltage_{axis} = -foc_vbus_safe()")
            self.assertLess(use, promote)
            self.assertLess(promote, queue)
            self.assertIn(f"FOC.nfo_v{axis} = {input_name};", current_loop)

    def test_phase_voltage_uses_sw_trigger_not_pwm_hw_trigger(self):
        """ADC1 的 4 路队列若与 ADC0 共用同一 TRGO, ISR 会读到正在写的帧,
        快照会卡在旧值 (2026-11-25 实机: 三相电压恒定、std 0.2V)。"""
        # 电流仍用 PWM 硬件触发 (TRG0A)
        self.assertIn("TRGM_TRGOCFG_ADCX_PTRGI0A", ADC)
        self.assertEqual(ADC.count("HPM_TRGM0_INPUT_SRC_PWM0_TRGO_0"), 1)
        # 相电压不接 TRGM 硬件触发, 改为 ISR 隔拍软件触发
        self.assertNotIn("TRGM_TRGOCFG_ADCX_PTRGI0B", ADC)
        self.assertIn("void adc1_request_voltages", ADC)
        self.assertIn("adc16_trigger_pmt_by_sw(HPM_ADC1, ADC1_TRIG_CH)", ADC)
        self.assertEqual(ADC.count("adc16_pmt_config_t pmt_cfg = {0};"), 2)

    def test_isr_reads_voltage_frame_before_triggering_next_one(self):
        """ADC1 由电流 ISR 独占，任务只读取经过验证的快照。"""
        midpoint = FOC[
            FOC.index("bool foc_adc_midpoint") :
            FOC.index("void foc_update_voltages")
        ]
        self.assertNotIn("adc1_read_all", midpoint)
        self.assertIn("FOC.va_raw", midpoint)
        self.assertIn("FOC.vadc_frames", midpoint)

        update = FOC[
            FOC.index("void foc_update_voltages") :
            FOC.index("PWM 外设死区")
        ]
        self.assertNotIn("adc1_read_all", update)
        self.assertIn("FOC.adc_voltage_missed++", update)
        # 单帧校验失败要能自愈: 必须"连续 20ms 无新帧"才记一次,
        # 不能每拍直接累计 (否则偶发丢帧 3ms 就误报 FOC_FAULT_ADC)
        self.assertIn("stale_cnt", update)
        self.assertIn("stale_cnt >= 20U", update)
        # 有效母线帧的量程端点也必须报告给独立的保护逻辑。
        self.assertIn("FOC.Vbus = (float)vbus_raw", update)
        self.assertNotRegex(update, r"if\s*\([^\n]*vbus_raw")
        self.assertNotIn("adc1_read_all", ADC)

        # 相电压: 软件触发 + 隔拍读取 (触发后 50µs 整帧才写完,
        # 下一次触发在 100µs 后, DMA 缓冲绝对静止)
        self.assertIn("adc1_request_voltages();", FOC)
        self.assertIn("vdiv >= 2U", FOC)
        callback = FOC.split("void foc_adc_callback(", 1)[1]
        self.assertLess(callback.index("adc1_latest_voltages("),
                        callback.index("adc1_request_voltages();"))
        latest = ADC[
            ADC.index("bool adc1_latest_voltages") :
            ADC.index("void adc_callback_set")
        ]
        self.assertIn("HPM_ADC1->TRG_CMPT_FLAG = (1U << ADC1_TRIG_CH);", latest)
        self.assertIn("bad_voltage_frames++", latest)

    def test_vsrc_switch_is_blended_and_never_resets_observer(self):
        """0x67 可在 USB 中断随时下发; reset 观测器会让无感闭环判失锁关断。"""
        setter = FOC[
            FOC.index("void foc_set_vsrc_measured") :
            FOC.index("uint8_t foc_get_vsrc_measured")
        ]
        self.assertNotIn("foc_nfo_reset()", setter)
        self.assertIn("g_vsrc_target", setter)
        self.assertIn("FOC_VSRC_BLEND_STEP", FOC)

        current = FOC[
            FOC.index("static void foc_current(") :
            FOC.index("FOC.Iq = i_q;")
        ]
        self.assertIn("obs_va += g_vsrc_blend", current)
        self.assertIn("obs_vb += g_vsrc_blend", current)
        self.assertIn("hypotf(ca - obs_va", current)
        self.assertIn("FOC_VMEAS_SIGN (+1.0f)", FOC)

    def test_phase_voltage_divider_and_rc_compensation(self):
        """原理图 10k+10k+1k → 21:1; R_eq∥C = 0.952ms, 观测器必须正交补偿。"""
        header = (ROOT / "core/outer/inc/foc.h").read_text(encoding="utf-8")
        self.assertIn("#define FOC_VPHASE_DIVIDER (21.0f)", header)
        # VBUS 是 16:1 (台架实测), 与相电压 21:1 不是同一网络
        self.assertIn("#define FOC_VBUS_DIVIDER (16.0f)", header)
        self.assertIn("#define FOC_VSRC_TAU_S (0.952e-3f)", header)
        self.assertIn("volatile float vsrc_tau;", header)

        current = FOC[
            FOC.index("static void foc_current(") :
            FOC.index("FOC.Iq = i_q;")
        ]
        # v_true = v·(1+jωτ) 在 αβ 上展开成一次正交交叉项
        self.assertIn("float wt = phase_vel * FOC.vsrc_tau;", current)
        self.assertIn("float ca = ma - wt * mb;", current)
        self.assertIn("float cb = mb + wt * ma;", current)
        # 诊断必须比"补偿后"与重建, 不能拿补偿前的值比
        self.assertIn("hypotf(ca - obs_va, cb - obs_vb)", current)

        usb_h = (ROOT / "core/outer/inc/usb_driver.h").read_text(encoding="utf-8")
        self.assertIn("#define USB_CMD_SET_VSRC_TAU 0x68", usb_h)
        self.assertIn("foc_set_vsrc_tau(value * 1e-3f);", USB)

    def test_online_tunables_avoid_reflash(self):
        """台架要调的参数都得能在线改, 否则每改一次就多烧一轮固件。"""
        usb_h = (ROOT / "core/outer/inc/usb_driver.h").read_text(encoding="utf-8")
        for cmd in ("USB_CMD_SET_VSRC", "USB_CMD_SET_VSRC_TAU",
                    "USB_CMD_SET_FLUX_LINKAGE", "USB_CMD_SET_DEAD_NS"):
            self.assertIn(cmd, usb_h)
        header = (ROOT / "core/outer/inc/foc.h").read_text(encoding="utf-8")
        self.assertIn("volatile float dead_comp_ns;", header)
        self.assertIn("bool foc_set_flux_linkage(float wb);", header)
        # 死区补偿必须读在线量, 不能再用编译期宏, 否则在线改了不生效
        self.assertNotIn("(float)DT_DEAD_NS * 1e-9f", FOC)
        # 使用处读的是渐变后的当前值, 不是目标值 (突变会拉出大电流)
        self.assertEqual(FOC.count("g_dead_ns_cur * 1e-9f"), 2)
        self.assertIn("FOC_DEAD_NS_SLEW", FOC)
        # 改 λ 必须复位观测器 (nfo_init 缓存了 λ²/1/λ/径向增益), 且仅失能时允许
        i = FOC.index("bool foc_set_flux_linkage")
        blk = FOC[i:i + 600]
        self.assertIn("foc_nfo_reset();", blk)
        self.assertIn("FOC.is_armed", blk)

    def test_midpoint_fails_when_phase_voltage_queue_is_dead(self):
        """ADC1 不出帧时 Va_midpoint 会被静默标成 0, 必须显式判失败。"""
        midpoint = FOC[
            FOC.index("bool foc_adc_midpoint") :
            FOC.index("void foc_update_voltages")
        ]
        self.assertIn("const uint32_t frames0 = FOC.vadc_frames;", midpoint)
        self.assertIn("FOC.vadc_frames == frames0", midpoint)

    def test_abort_disarms_before_switching_angle_source(self):
        """运行中 abort 若不先关断, 电流矢量会瞬间跳到陈旧的编码器角。"""
        fn = FOC[
            FOC.index("void foc_sensorless_abort") :
            FOC.index("bool foc_sensorless_active")
        ]
        self.assertIn("disable_bldc_pwm_output();", fn)
        self.assertIn("FOC.is_armed", fn)
        self.assertNotIn("foc_disarm();", fn)  # 会经 foc_disarm 递归

    def test_disarm_keeps_calibration_in_its_current_stage(self):
        disarm = FOC.split("void foc_disarm(void)", 1)[1].split("\n}", 1)[0]
        self.assertNotIn("foc_sensorless_abort();", disarm)
        self.assertNotIn("foc_request_stage(", disarm)
        self.assertIn("foc_sensorless_reset();", disarm)
        reset = FOC.split("static void foc_sensorless_reset(void)", 1)[1]
        reset = reset.split("\n}", 1)[0]
        self.assertIn("sl_abort(&g_sl);", reset)
        self.assertNotIn("foc_request_stage(", reset)

    def test_nfo_loss_detection_uses_quality_after_grace(self):
        """数值有限但观测失效 (磁链越界 / 转速出范围) 也必须能判失锁。"""
        seg = SL[SL.index("case SL_NFO:") :]
        self.assertIn("SL_NFO_GRACE_S", seg)
        self.assertIn("!nfo_valid", seg)
        self.assertIn("SL_ERR_NFO_LOST", seg)

    def test_if_stage_speed_setpoint_does_not_depend_on_encoder(self):
        """I-f 阶段速度给定必须来自 if_hz, 拔编码器后不能退化成 0。"""
        fn = FOC[
            FOC.index("float foc_sensorless_speed_rps") :
            FOC.index("void foc_set_vsrc_measured")
        ]
        self.assertIn("g_sl.elec_vel / (M_2PI * (float)Config.pole_pairs)", fn)
        self.assertIn(
            "Controller.vel_setpoint = foc_sensorless_speed_rps();", CTRL
        )

    def test_resistance_calibration_leaves_pwm_writes_to_adc_callback(self):
        self.assertIn("foc_set_resistance_voltage(r_volt);", CAL)
        self.assertNotRegex(CAL, r"\b(?:pwm_set_duty|FOC_voltage)\(")
        callback = FOC.split("void foc_adc_callback(", 1)[1]
        self.assertIn("float voltage = resistance_voltage;", callback)

    def test_link_timeout_starts_with_run_and_only_heartbeat_refreshes_it(self):
        self.assertRegex(
            USB, r"case USB_CMD_HEARTBEAT:\s+foc_heartbeat_from_isr\(\);"
        )
        self.assertEqual(USB.count("foc_heartbeat_from_isr();"), 1)
        run_entry = TASK.split("static void enter_state", 1)[1].split(
            "case CALIBRATION:", 1
        )[0]
        self.assertIn("s_last_heartbeat_tick = xTaskGetTickCount();", run_entry)
        self.assertRegex(
            TASK, r"if \(FOC\.is_armed && heartbeat_timed_out\(\)\) \{\s+"
            r"foc_disarm\(\);\s+foc_fault_request\(IDLE\);"
        )

    def test_current_limit_stays_below_configured_phase_overcurrent(self):
        self.assertRegex(USB, r"case USB_CMD_SET_CURRENT_LIMIT:")
        branch = USB.split("case USB_CMD_SET_CURRENT_LIMIT:", 1)[1].split(
            "case ", 1
        )[0]
        self.assertIn("#define CURRENT_LIMIT_PHASE_RATIO 0.9f", USB)
        self.assertIn("Config.protect_over_current * CURRENT_LIMIT_PHASE_RATIO", branch)
        self.assertIn("clampf(value, CURRENT_LIMIT_MIN_A, hi)", branch)
        self.assertNotIn("protect_over_current =", branch)
        phase = USB.split("case USB_CMD_SET_PHASE_OC:", 1)[1].split("case ", 1)[0]
        self.assertIn("limit * CURRENT_LIMIT_PHASE_RATIO", phase)
        self.assertLess(phase.index("Config.current_limit = fminf("),
                        phase.index("Config.protect_over_current = limit;"))
        bus = USB.split("case USB_CMD_SET_IBUS_OC:", 1)[1].split("case ", 1)[0]
        self.assertIn("Config.protect_i_bus_max = clampf(", bus)
        self.assertIn("FOC.Ibus_filt > Config.protect_i_bus_max", TASK)
        self.assertIn("CLIM=%.5g,IBUSOC=%.5g,PHASEOC=%.5g", VOFA)
        self.assertIn("Config.current_limit, Config.protect_i_bus_max,", VOFA)

    def test_nfo_handover_seeds_torque_current_not_zero(self):
        transfer = FOC.split("static void foc_if_handover_current(", 1)[1]
        transfer = transfer.split("\n}", 1)[0]
        self.assertIn("CLAMP(sl_if_hold_iq(&g_sl), -limit, limit)", transfer)
        self.assertIn("g_sl.angle - g_sl.if_angle", transfer)
        self.assertIn("park_transform(0.0f, hold, phase_delta, id, iq);", transfer)
        self.assertIn("g_sl.id_base = *id;", transfer)
        self.assertIn("Controller.vel_integrator = *iq;", transfer)
        self.assertIn("Controller.cur_setpoint = *iq;", transfer)


    def test_nfo_control_angle_is_rate_limited(self):
        """SL_NFO 的控制角必须限速, 不能被观测器相位尖峰带飞。

        台架接管后 ~110ms 过流的机制: PLL 速度尖峰在 4 拍内把相位推偏
        十几度, 逆 Park 的电压矢量跟着跳, 在 L=2.64µH 上一拍就是 3A+。
        前馈项有 g_nfo_speed_filt 的 slew 保护, 但 phase 没有, 所以必须在
        状态机里对每拍角增量限幅。
        """
        self.assertIn("#define SL_MAX_PHASE_STEP", SL)
        nfo_branch = SL.split("case SL_NFO:", 1)[1]
        self.assertIn("wrap_pi(target - prev)", nfo_branch)
        self.assertIn("SL_MAX_PHASE_STEP", nfo_branch)
        # 限幅必须在 wrap 之后、写回之前, 否则跨 0/2π 时会被当成大跳变
        self.assertLess(nfo_branch.index("wrap_pi(target - prev)"),
                        nfo_branch.index("sl->angle = wrap_2pi(prev + d)"))

    def test_nfo_handover_publishes_current_before_next_speed_task(self):
        transfer = FOC.split("static void foc_if_handover_current(", 1)[1]
        transfer = transfer.split("\n}", 1)[0]
        self.assertLess(transfer.index("FOC.Iq_set = *iq;"),
                        transfer.index("g_sl_closed = true;"))
        self.assertRegex(FOC, r"if \(!g_sl.direct && !g_sl_closed\)\s+"
                              r"foc_if_handover_current\(&id_sl, &iq_sl\);")
        self.assertIn("foc_sensorless_nfo_after_if() && !g_sl_closed", FOC)

        # ADC 可以抢占已经进入 I-f 分支的速度任务。
        override = CTRL.split("if (foc_sensorless_override_idq())", 1)[1]
        override = override.split("return;", 1)[0]
        self.assertNotIn("FOC.Iq_set =", override)
        self.assertNotIn("Controller.vel_integrator =", override)

    def test_nfo_phase_tracker_and_speed_feedback_remain_rate_limited(self):
        adc = FOC.split("if (g_sl_ready && sl_active(&g_sl))", 1)[1]
        tracking = adc.split("if ((prev != SL_NFO)", 1)[0]
        self.assertIn("float nfo_phase = FOC.nfo_phase;", tracking)
        self.assertIn("prev == SL_NFO && !acquiring && isfinite(nfo_phase)",
                      tracking)
        self.assertRegex(
            tracking,
            r"sl_track_nfo_phase\(tracked_nfo_phase,\s*"
            r"&tracked_nfo_vel, nfo_phase, nfo_elec_vel,\s*"
            r"CURRENT_MEASURE_PERIOD\)",
        )
        self.assertIn("bool reversal_bridge = g_nfo_reversal_active;", tracking)
        self.assertRegex(
            tracking,
            r"sl_nfo_phase\s*=\s*reversal_bridge \?\s*"
            r"g_nfo_reversal_phase : nfo_phase;")
        self.assertRegex(
            tracking,
            r"sl_nfo_vel\s*=\s*reversal_bridge \?\s*"
            r"g_nfo_reversal_elec_vel : tracked_nfo_vel;",
        )
        self.assertNotRegex(tracking, r"FOC\.nfo_phase\s*=")
        self.assertRegex(
            adc,
            r"feedforward_elec_vel = g_nfo_reversal_active \?\s*"
            r"g_nfo_reversal_elec_vel : g_nfo_speed_filt;",
        )

        reversal = FOC.split("static void foc_nfo_update_reversal_state", 1)[1]
        self.assertIn("g_nfo_reversal_phase = g_sl.angle;", reversal)
        self.assertRegex(
            reversal,
            r"fabsf\(Config\.velocity_ramp_rate\)\s*\*\s*CURRENT_MEASURE_PERIOD",
        )
        self.assertIn("foc_nfo_update_reversal_state(float observed_phase)",
                      FOC)
        self.assertIn("g_nfo_reversal_phase = observed_phase;", reversal)
        self.assertIn("observer_phase_available", reversal)
        self.assertIn("NFO_REVERSAL_ENCODER_MAX_AGE_TICKS", reversal)
        self.assertIn("isfinite(encoder.phase_vel)", reversal)
        self.assertIn("g_nfo_reversal_source = 1U;", reversal)
        self.assertIn("g_nfo_reversal_source = 2U;", reversal)
        self.assertIn("g_nfo_reversal_source = 3U;", reversal)
        self.assertIn("nfo_observer.valid && isfinite(relock_speed)", reversal)
        self.assertNotIn("FOC.nfo_valid > 0.5f", reversal)
        self.assertIn("NFO_REVERSAL_PHASE_RELOCK_RAD", reversal)

        nfo_branch = SL.split("case SL_NFO:", 1)[1]
        self.assertIn("wrap_pi(target - prev)", nfo_branch)
        self.assertIn("SL_MAX_PHASE_STEP", nfo_branch)
        self.assertIn("#define FOC_NFO_FEEDBACK_FILTER_ALPHA 0.008f", FOC)
        self.assertIn("#define FOC_NFO_SPEED_SLEW 0.5f", FOC)

    def test_observer_bandwidth_left_conservative(self):
        """观测器带宽不允许为了压噪声而擅自降低。

        试过 PLL 20/25Hz 与 radial 5Hz: 前者让 accel-decel 跟踪超门限,
        后者让低速偏置场景误报 valid。观测器要保持全速域通用, 噪声问题
        在控制侧解决。
        """
        NFO_H = (ROOT / "core/outer/inc/nfo.h").read_text(encoding="utf-8")
        self.assertIn("#define NFO_PLL_NATURAL_HZ 45.0f", NFO_H)
        self.assertIn("#define NFO_RADIAL_BANDWIDTH_HZ 1.0f", NFO_H)
        # nfo.c 里不能再有第二份覆盖定义 (注释里提到名字不算)
        NFO_C = (ROOT / "core/outer/src/nfo.c").read_text(encoding="utf-8")
        self.assertNotRegex(NFO_C, r"(?m)^#define NFO_PLL_NATURAL_HZ")


    def test_sensorless_failure_returns_to_idle_and_unlocks_requests(self):
        """无感失败后必须能直接重试, 不需要复位板子。

        2026-11-25 实机: SL_FAILED 只关断 PWM, 没有请求状态转移, stage 卡在
        RUN -> foc_sensorless_start() 里 `stage == RUN` 直接拒绝 -> 每次失败
        都要 JLink 复位。补两处:
          1. 失败分支置 foc_fault_request(IDLE);
          2. CLEAR_FAULT 在 IDLE 且未使能时调 foc_clear_fault_req() 解锁请求槽,
             否则 s_fault_req=1 会把后续 SL_START / MOTOR_ENABLE 全部丢掉。
        主动中止 (0x31) 用 foc_request_stage(IDLE), 不能锁槽。
        """
        # 1. 失败分支请求回 IDLE
        fail_branch = FOC.split("g_sl.state == SL_ABORTED", 1)[1].split(
            "return;", 1)[0]
        self.assertIn("foc_fault_request(IDLE);", fail_branch)
        # 2. 中止走非锁槽路径
        abort_fn = FOC.split("void foc_sensorless_abort(void)", 1)[1].split(
            "\n}", 1)[0]
        self.assertIn("foc_request_stage(IDLE);", abort_fn)
        self.assertNotIn("foc_fault_request(", abort_fn)
        # 3. 清故障时解锁请求槽
        clear_branch = TASK.split("if (s_clear_fault_pending)", 1)[1].split(
            "if (slow_tick)", 1)[0]
        self.assertIn("foc_clear_fault_req();", clear_branch)

    def test_sensorless_start_requires_idle_and_reports_rejection(self):
        start_fn = FOC.split("bool foc_sensorless_start(bool use_if)", 1)[1].split(
            "\n}", 1)[0]
        self.assertIn("if (stage != IDLE)", start_fn)
        self.assertIn("!foc_sensorless_mode_allowed(mode)", start_fn)
        self.assertIn("sl_start_direct(&g_sl)", start_fn)
        self.assertIn("sl_start_if(&g_sl, target < 0.0f)", start_fn)
        self.assertIn("id == USB_CMD_SENSORLESS_START_IF", USB)
        self.assertIn("g_sl_start_result = 10 + (int32_t)stage", start_fn)
        self.assertIn("if (!foc_request_stage(RUN))", start_fn)
        self.assertIn("g_sl_start_result = 5", start_fn)
        self.assertIn("foc_sensorless_start_result()", VOFA)
        self.assertIn("START=%ld", VOFA)
        self.assertIn("HBCNT=%lu", VOFA)
        self.assertIn("HBAGE=%lu", VOFA)
        self.assertIn("s_heartbeat_count++", TASK)

    def test_vofa_keeps_samples_until_cdc_accepts_them(self):
        send_fn = VOFA.split("void vofa_send(void)", 1)[1].split(
            "#define VOFA_PERIOD_MS", 1)[0]
        self.assertIn("uint16_t next_tail = vofa_tail;", send_fn)
        self.assertIn("if (vofa_transmit(send_buf", send_fn)
        accepted = send_fn.split("if (vofa_transmit(send_buf", 1)[1].split(
            "} else {", 1)[0]
        self.assertIn("vofa_tail = next_tail;", accepted)
        rejected = send_fn.split("} else {", 1)[1]
        self.assertIn("vofa_wave_tx_reject_count++", rejected)
        self.assertIn("VQMAX=%u", VOFA)
        self.assertIn("VDROP=%lu", VOFA)
        self.assertIn("VLOOP=%lu", VOFA)
        self.assertIn("VSEND=%lu", VOFA)

    def test_vofa_priority_stays_between_foc_and_encoder(self):
        self.assertIn("#define VOFA_TASK_PRIORITY 16U", VOFA)
        self.assertIn('xTaskCreate(Task_FOC, "foc", 512, NULL, 15, NULL)', TASK)
        self.assertIn("#define ENCODER_TASK_PRIORITY 20U", ENCODER)
        self.assertIn('xTaskCreate(Vofa_task, "vofa", 512, NULL, '
                      'VOFA_TASK_PRIORITY,', VOFA)

    def test_vofa_task_skips_missed_periods(self):
        task = VOFA.split("static void Vofa_task(void *argument)", 1)[1].split(
            "void vofa_start(void)", 1)[0]
        self.assertIn("vTaskDelay(pdMS_TO_TICKS(VOFA_PERIOD_MS))", task)
        self.assertNotIn("vTaskDelayUntil", task)

    def test_encoder_sampling_rate_matches_task_cadence(self):
        ENCODER_H = (ROOT / "core/outer/inc/encoder.h").read_text(encoding="utf-8")
        self.assertIn("#define ENCODER_UPDATE_FREQ (2500U)", ENCODER_H)
        self.assertIn("#define ENCODER_TASK_PRIORITY 20U", ENCODER)
        self.assertRegex(
            ENCODER,
            r'xTaskCreate\(Encoder_task, "enc", 512, NULL,\s+'
            r'ENCODER_TASK_PRIORITY, NULL\)',
        )


    def test_20khz_trace_is_auto_armed_on_nfo_entry(self):
        """接管瞬间必须自动开录, 且录波不占 ISR 预算。

        200Hz 遥测在接管后 145ms 只有 29 点, 看不到观测器自激是从哪一拍
        开始的。20kHz 环形缓冲必须:
          1. 进 SL_NFO 那一拍自动 arm（手掐时机抓不到）;
          2. 采满自停, 数据保留到 0x6D 上传;
          3. push 只在 armed 时写, 平时只多一次判空 —— ISR 预算 50µs 很紧。
        """
        self.assertIn("#define FOC_TRACE_NCH", FOC_H)
        self.assertIn("#define FOC_TRACE_LEN", FOC_H)
        # 进 NFO 的瞬间 arm
        entry = FOC.split("prev != SL_NFO", 1)[1].split("angle_blend_ticks", 1)[0]
        self.assertIn("foc_trace_arm();", entry)
        # push 在 ISR 里, 且在函数最前面
        isr = FOC.split("void foc_adc_callback(", 1)[1]
        self.assertLess(isr.index("foc_trace_push();"),
                        isr.index("g_dead_ns_cur"))
        # push 必须先判 state, 否则未 arm 时也在写缓冲
        push_fn = FOC.split("static inline void foc_trace_push(void)", 1)[1]
        self.assertLess(push_fn.index("g_trace_state != 1U"),
                        push_fn.index("g_trace_buf[h][0]"))
        # 必须是"环形覆盖 + 失锁冻结", 不是"采满即停":
        # 失锁时刻实测在 60~200ms 之间浮动, 采满即停的窗口常常落在失锁之前,
        # 第一次验证就正好什么都看不到。
        # 过流 trip 不经 SL_FAILED, 必须在 push 里也判一次"已关断即冻结",
        # 否则 trace 会用最后一拍的 snap 填满缓冲 (dump 出来全是常数)
        self.assertIn("!FOC.is_armed", push_fn)
        # 绕圈块里只能记 wrapped, 不能停采 (停采就是原来的"采满即停"bug)
        wrap_block = push_fn.split("if (h >= FOC_TRACE_LEN)")[1].split("}")[0]
        self.assertIn("g_trace_wrapped = 1U;", wrap_block)
        self.assertIn("h = 0U;", wrap_block)
        self.assertNotIn("g_trace_state", wrap_block)
        self.assertIn("void foc_trace_freeze(void)", FOC)
        self.assertIn("foc_trace_freeze();", FOC.split("SL_ABORTED", 1)[1])
        # 上传必须带 START, 否则环形数据的时间顺序是错的
        self.assertIn("START=%u", VOFA)
        self.assertIn("foc_trace_start()", VOFA)
        # 上传走任务分块, 不在 ISR 里发
        self.assertIn("void vofa_dump_trace(void)", VOFA)
        self.assertRegex(USB, r"case USB_CMD_TRACE_ARM:\s+foc_trace_arm\(\);")
        self.assertRegex(USB, r"case USB_CMD_TRACE_DUMP:\s+vofa_request_trace\(\);")


    def test_takeover_runs_current_openloop_before_speed_loop(self):
        transfer = FOC.split("static void foc_if_handover_current(", 1)[1]
        transfer = transfer.split("\n}", 1)[0]
        self.assertIn("if (ticks >= blend && ticks >= g_sl_openloop_ticks)", transfer)
        self.assertIn("Controller.vel_setpoint = foc_sensorless_speed_rps();", transfer)
        self.assertIn("if (ticks < g_sl_openloop_ticks)", transfer)
        self.assertIn("*iq += CLAMP(target - *iq, -step, step);", transfer)
        self.assertRegex(USB, r"case USB_CMD_SL_OPENLOOP:")
        self.assertIn("#define USB_CMD_SL_OPENLOOP", USB_H)

    def test_manual_param_mode_unlocks_sensorless_without_encoder_calib(self):
        """手动填参模式允许免编码器跑无感, 但有感使能仍必须校验 calib_valid。"""
        cfg_h = (ROOT / "core/outer/inc/config.h").read_text(encoding="utf-8")
        self.assertIn("#define PARAM_MODE_AUTO_CALIB 0", cfg_h)
        self.assertIn("#define PARAM_MODE_MANUAL     1", cfg_h)
        self.assertIn("int32_t param_mode;", cfg_h)

        # 有感使能 (0x21) 仍必须检查 Config.calib_valid, 防止未对齐编码器飞车
        enable_branch = USB.split("case USB_CMD_MOTOR_ENABLE:", 1)[1].split("break;", 1)[0]
        self.assertIn("if (!Config.calib_valid)", enable_branch)

        # 无感启动与观测器使用 foc_sensorless_params_ready()
        sl_branch = USB.split("case USB_CMD_SENSORLESS_START_IF:", 1)[1].split("break;", 1)[0]
        self.assertIn("if (!foc_sensorless_params_ready())", sl_branch)
        self.assertIn("foc_sensorless_params_ready()", FOC)
        for cmd in ("USB_CMD_SET_PARAM_MODE", "USB_CMD_SET_POLE_PAIRS",
                    "USB_CMD_SET_PHASE_RESISTANCE", "USB_CMD_SET_PHASE_INDUCTANCE",
                    "USB_CMD_SET_VELOCITY_LIMIT", "USB_CMD_SET_VEL_RAMP",
                    "USB_CMD_SET_CUR_RAMP"):
            self.assertIn(cmd, USB_H)
            self.assertIn(cmd, USB)
        self.assertIn("PMODE=%ld", VOFA)
        # 自动校准完成后必须切回自动校准模式
        self.assertIn("Config.param_mode = PARAM_MODE_AUTO_CALIB;", CAL)


if __name__ == "__main__":
    unittest.main()
