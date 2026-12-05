# -*- coding: utf-8 -*-
import unittest

from PySide6.QtCore import QEvent, QPointF, Qt
from PySide6.QtGui import QMouseEvent
from PySide6.QtWidgets import QApplication

from focscope.channels import (ChannelModel, NCH, CHANNELS, FAULT_TEXT,
                               DEFAULT_GROUP_ORDER, normalize_group_order)
from focscope.fwconfig import _parse_faults, _parse_fs
from focscope.panels import ChannelDialog, RightDataPanel


class TestChannelModel(unittest.TestCase):
    def test_reads_telemetry_sample_rate_before_legacy_comments(self):
        source = "/* 5 kHz / division */\n#define VOFA_SAMPLE_RATE_HZ (200U)\n"
        self.assertEqual(_parse_fs(source, ""), 200.0)

    def test_default_visibility(self):
        m = ChannelModel()
        self.assertFalse(m.shown[0])
        self.assertTrue(m.shown[6] and m.shown[7])
        self.assertEqual(m.shown_channels(), [6, 7])
        self.assertEqual(m.TOP_CHANNELS, (0, 1, 2))

    def test_value_gain_offset(self):
        m = ChannelModel()
        m.gain[0], m.off[0] = 2.0, 1.0
        self.assertEqual(m.value(0, 3.0), 7.0)

    def test_cfg_roundtrip(self):
        m = ChannelModel()
        m.disp[0] = "自定义"
        m.gain[5] = 12.5
        m.off[5] = -1.0
        m.shown[4] = True
        m2 = ChannelModel()
        m2.load_cfg(m.to_cfg())
        self.assertEqual(m2.disp[0], "自定义")
        self.assertEqual(m2.gain[5], 12.5)
        self.assertEqual(m2.off[5], -1.0)
        self.assertTrue(m2.shown[4])

    def test_firmware_order(self):
        self.assertEqual(NCH, len(CHANNELS))
        self.assertEqual(CHANNELS[0][0], "Ia")
        self.assertIn("母线电压", CHANNELS[9][1])
        self.assertIn("母线电流", CHANNELS[21][1])
        self.assertEqual([c[:3] for c in CHANNELS[22:25]], [
            ("pos_target", "机械目标角", "rad"),
            ("pos_actual", "机械实际角", "rad"),
            ("pos_error", "跟随误差", "rad"),
        ])
        self.assertEqual([c[:3] for c in CHANNELS[25:31]], [
            ("nfo_phase", "NFO+PLL估算电角度", "rad"),
            ("nfo_phase_vel", "NFO+PLL估算电角速度", "rad/s"),
            ("nfo_phase_error", "NFO角度减编码器角度", "rad"),
            ("nfo_flux", "NFO估算磁链幅值", "Wb"),
            ("nfo_valid", "NFO有效且与编码器角度一致", ""),
            ("nfo_flux_phase", "NLFO磁链向量原始角度", "rad"),
        ])
        self.assertEqual([c[:3] for c in CHANNELS[31:39]], [
            ("nfo_valpha", "NFO输入α轴电压", "V"),
            ("nfo_vbeta", "NFO输入β轴电压", "V"),
            ("duty_a_base", "补偿前A相基准占空比", ""),
            ("duty_b_base", "补偿前B相基准占空比", ""),
            ("duty_c_base", "补偿前C相基准占空比", ""),
            ("duty_a_comp", "补偿后A相实际占空比", ""),
            ("duty_b_comp", "补偿后B相实际占空比", ""),
            ("duty_c_comp", "补偿后C相实际占空比", ""),
        ])
        self.assertEqual(CHANNELS[51][:3],
                         ("control_phase", "电流环实际控制角", "rad"))
        self.assertEqual(CHANNELS[52][:3],
                         ("nfo_reversal_active", "桥接角来源0关1编码器2NFO3模型", ""))
        self.assertEqual(CHANNELS[53][:3],
                         ("nfo_vel", "NFO+PLL估算转速", "rps"))
        self.assertEqual(FAULT_TEXT[0], "无")

    def test_reads_c_block_comment_on_fast_overcurrent_code(self):
        labels, codes = _parse_faults(
            "#define FOC_FAULT_NONE 0\n"
            "#define FOC_FAULT_PHASE_OC_ISR 6 /* 相过流硬限幅 */\n"
            "#define FOC_FAULT_ENCODER 7 // 编码器停更\n"
        )
        self.assertEqual(codes["PHASE_OC_ISR"], 6)
        self.assertEqual(labels[6], "相过流硬限幅")
        self.assertEqual(labels[7], "编码器停更")

    def test_parses_bitmask_faults(self):
        # 新版固件: 位掩码 (1u << n)
        labels, codes = _parse_faults(
            "#define FOC_FAULT_PHASE_OC (1u << 0)\n"
            "#define FOC_FAULT_OVER_VOLTAGE (1u << 1) /* 母线过压 */\n"
            "#define FOC_FAULT_UNDER_VOLTAGE (1u << 2) /* 母线欠压 */\n"
        )
        self.assertEqual(codes["PHASE_OC"], 1)
        self.assertEqual(codes["OVER_VOLTAGE"], 2)
        self.assertEqual(codes["UNDER_VOLTAGE"], 4)
        # labels 的 key 是 bit 序号
        self.assertEqual(labels[1], "母线过压")
        self.assertEqual(labels[2], "母线欠压")

    def test_fault_texts_expands_concurrent_faults(self):
        from focscope.channels import fault_texts
        mask = (1 << 1) | (1 << 2)  # 过压 | 欠压
        texts = fault_texts(mask)
        self.assertIn("母线过压", texts)
        self.assertIn("母线欠压", texts)
        self.assertEqual(fault_texts(0), ["无"])


class TestWaveformChannels(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication(
            ["foc-scope-test", "-platform", "offscreen"]
        )

    def test_waveform_views_skip_debug_channels_without_shifting_later_channels(self):
        model = ChannelModel()
        model.load_cfg({"shown": [True] * NCH, "name": [c[1] for c in CHANNELS]})
        visible = [*range(26), 51, 53]
        self.assertEqual(model.shown_channels(), visible)

        panel = RightDataPanel(model)
        self.addCleanup(panel.close)
        expected_grouped = [
            0, 1, 2, 16, 3, 4, 5, 8,
            6, 7, 15,
            53, 25, 51,
            9, 21,
            22, 23, 24, 14,
            10, 11, 12, 13, 17, 18, 19, 20,
        ]
        self.assertEqual(list(panel.rows), expected_grouped)
        self.assertEqual(set(panel.rows), set(visible))
        dialog = ChannelDialog(model)
        self.addCleanup(dialog.close)
        self.assertEqual(dialog.table.rowCount(), len(visible))
        self.assertEqual(dialog.table.item(len(visible) - 2, 0).text(), "control_phase")
        self.assertEqual(dialog.table.item(len(visible) - 2, 1).text(), "I/f 强拖电角度")
        self.assertEqual(dialog.table.item(len(visible) - 1, 0).text(), "nfo_vel")
        self.assertEqual(dialog.table.item(len(visible) - 1, 1).text(), "NFO+PLL估算转速")
        dialog.table.item(len(visible) - 2, 1).setText("实际控制角")
        dialog._set_all(True)
        dialog._accept()
        self.assertEqual(model.shown_channels(), visible)
        self.assertEqual(model.disp[51], "实际控制角")


class TestGroupOrder(unittest.TestCase):
    """右侧数据面板的分组可以拖动重排, 顺序存进配置."""

    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication(
            ["foc-scope-test", "-platform", "offscreen"]
        )

    def test_default_order(self):
        self.assertEqual(DEFAULT_GROUP_ORDER[:6],
                         ["电流", "速度", "无感", "母线", "位置", "电压与状态"])
        self.assertEqual(ChannelModel().group_order, DEFAULT_GROUP_ORDER)

    def test_normalize_drops_unknown_and_appends_missing(self):
        self.assertEqual(normalize_group_order(["位置", "瞎写", "电流"]),
                         ["位置", "电流", "速度", "无感", "母线", "电压与状态", "其他"])
        self.assertEqual(normalize_group_order(None), DEFAULT_GROUP_ORDER)

    def test_saved_order_round_trip(self):
        m = ChannelModel()
        m.group_order = ["母线", "电流", "速度", "无感", "位置", "电压与状态", "其他"]
        m2 = ChannelModel()
        m2.load_cfg(m.to_cfg())
        self.assertEqual(m2.group_order, m.group_order)
        self.assertEqual(m2.to_cfg()["group_order"], m.group_order)

    def _drag(self, panel, title, target, ratio=0.75, on_row=False):
        """模拟真实分发: 按下命中光标下的控件, 移动/松开仍然回到它."""
        box = panel.sortbox
        cur = box.find(title)
        nxt = box.find(target)
        src = cur.rows[1] if on_row else cur.grip
        gp = src.mapToGlobal(src.rect().center())
        hit = panel.childAt(panel.mapFromGlobal(gp)) or src

        def send(kind, y, button):
            ev = QMouseEvent(kind, QPointF(1, 1), QPointF(gp.x(), y), button,
                             Qt.LeftButton, Qt.NoModifier)
            self.app.sendEvent(hit, ev)
            self.app.processEvents()

        send(QEvent.MouseButtonPress, gp.y(), Qt.LeftButton)
        y = nxt.mapToGlobal(nxt.rect().topLeft()).y() + nxt.height() * ratio
        send(QEvent.MouseMove, y, Qt.NoButton)
        send(QEvent.MouseButtonRelease, y, Qt.LeftButton)

    def test_drag_block_moves_group_and_updates_model(self):
        model = ChannelModel()
        panel = RightDataPanel(model)
        self.addCleanup(panel.close)
        panel.resize(300, 900)
        panel.show()
        self.app.processEvents()

        box = panel.sortbox
        self.assertEqual(box.order(), DEFAULT_GROUP_ORDER[:6])

        fired = []
        panel.orderChanged.connect(lambda: fired.append(1))
        self._drag(panel, "电流", "速度")

        self.assertEqual(box.order()[:2], ["速度", "电流"])
        self.assertEqual(model.group_order[:2], ["速度", "电流"])
        self.assertEqual(len(fired), 1)
        # 拖动结束后卡片投影要恢复, 否则界面会变成一张平板
        self.assertTrue(all(b.graphicsEffect() is not None for b in box.blocks))
        self.assertIsNone(box._ghost)

    def test_drag_upward_from_grip_also_works(self):
        model = ChannelModel()
        panel = RightDataPanel(model)
        self.addCleanup(panel.close)
        panel.resize(300, 900)
        panel.show()
        self.app.processEvents()

        box = panel.sortbox
        self._drag(panel, "电压与状态", "位置", ratio=0.2)
        self.assertEqual(box.order()[-2:], ["电压与状态", "位置"])

    def test_only_grip_shows_hand_cursor(self):
        model = ChannelModel()
        panel = RightDataPanel(model)
        self.addCleanup(panel.close)
        panel.resize(300, 900)
        panel.show()
        self.app.processEvents()

        block = panel.sortbox.find("电流")
        self.assertEqual(block.grip.cursor().shape(), Qt.OpenHandCursor)
        self.assertNotEqual(block.cursor().shape(), Qt.OpenHandCursor)
        self.assertNotEqual(block.head.cursor().shape(), Qt.OpenHandCursor)

    def test_press_on_data_row_does_not_start_drag(self):
        model = ChannelModel()
        panel = RightDataPanel(model)
        self.addCleanup(panel.close)
        panel.resize(300, 900)
        panel.show()
        self.app.processEvents()

        box = panel.sortbox
        row = box.find("电流").rows[1]
        gp = row.mapToGlobal(row.rect().center())
        hit = panel.childAt(panel.mapFromGlobal(gp)) or row
        ev = QMouseEvent(QEvent.MouseButtonPress, QPointF(1, 1), QPointF(gp),
                         Qt.LeftButton, Qt.LeftButton, Qt.NoModifier)
        self.app.sendEvent(hit, ev)
        self.app.processEvents()
        self.assertIsNone(box._drag)

    def test_click_on_checkbox_does_not_start_drag(self):
        model = ChannelModel()
        panel = RightDataPanel(model)
        self.addCleanup(panel.close)
        panel.resize(300, 900)
        panel.show()
        self.app.processEvents()

        box = panel.sortbox
        cb = panel.checks[0]
        gp = cb.mapToGlobal(cb.rect().center())
        ev = QMouseEvent(QEvent.MouseButtonPress, QPointF(1, 1), QPointF(gp),
                         Qt.LeftButton, Qt.LeftButton, Qt.NoModifier)
        self.app.sendEvent(cb, ev)
        self.app.processEvents()
        self.assertIsNone(box._drag)



if __name__ == "__main__":
    unittest.main()
