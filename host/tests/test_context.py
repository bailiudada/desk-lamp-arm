"""上下文层的单元测试。不需要网络、不需要硬件、不需要云端 key。

跑：``python -m unittest discover -s tests -v``
"""
from __future__ import annotations

import unittest

from lamp_host.brain.brain import Plan, StubBrain, api_name_to_tool
from lamp_host.brain.context import ContextManager, render_system_prompt
from lamp_host.brain.llm import BrainUnavailable, FallbackBrain


class TestSystemPrompt(unittest.TestCase):
    def test_contains_persona_rules_and_world(self):
        cm = ContextManager(persona="我是测试人格")
        cm.update_world(mode="follow", posture="hunch", light_bri=42)
        text = cm.messages()[0]["content"]
        self.assertIn("我是测试人格", text)
        self.assertIn("硬规则", text)
        self.assertIn("模式=follow", text)
        self.assertIn("姿态=hunch", text)
        self.assertIn("亮度42", text)

    def test_objects_rendered(self):
        cm = ContextManager()
        cm.set_objects([{"name": "杯子", "x": 12, "y": -3, "z": 0}])
        self.assertIn("杯子(12,-3,0)", cm.messages()[0]["content"])

    def test_offline_flagged(self):
        cm = ContextManager()
        cm.update_world(online=False)
        self.assertIn("设备=离线", cm.messages()[0]["content"])

    def test_vision_not_connected_is_stated_explicitly(self):
        """视觉从没推过结果时，不能写"桌面可见=无"——那会让模型以为桌子是空的。"""
        cm = ContextManager()
        self.assertFalse(cm.vision_ready)
        text = cm.messages()[0]["content"]
        self.assertIn("视觉未接入", text)
        self.assertNotIn("桌面可见=无", text)

    def test_empty_scene_after_push_is_plain_none(self):
        """推过空结果才是真的"桌上没东西"，两者不能混。"""
        cm = ContextManager()
        cm.set_objects([])
        self.assertTrue(cm.vision_ready)
        self.assertIn("桌面可见=无", cm.messages()[0]["content"])


class TestEvents(unittest.TestCase):
    def test_hunch_event_updates_posture(self):
        cm = ContextManager()
        cm.note_event("hunch", ["32"])
        self.assertEqual(cm.state.posture, "hunch")

    def test_arm_arrived_updates_pose_and_clears_busy(self):
        cm = ContextManager()
        cm.update_world(busy=True)
        cm.note_event("arm.arrived", ["15.0", "0.0", "10.0", "-40.0"])
        self.assertAlmostEqual(cm.state.arm["x"], 15.0)
        self.assertFalse(cm.state.busy)

    def test_bad_args_do_not_raise(self):
        cm = ContextManager()
        cm.note_event("arm.arrived", ["x", "y"])   # 固件理论上不会发，但别让解析炸掉
        self.assertIsNone(cm.state.arm)

    def test_unknown_event_only_records_name(self):
        cm = ContextManager()
        cm.note_event("whatever", ["1"])
        self.assertEqual(cm.state.last_event, "whatever")


class TestHistory(unittest.TestCase):
    def test_utterance_and_reply_recorded(self):
        cm = ContextManager()
        cm.note_utterance("开灯")
        cm.note_reply("好")
        msgs = cm.messages()
        self.assertEqual([m["role"] for m in msgs], ["system", "user", "assistant"])

    def test_snapshot_includes_current_utterance_without_persisting(self):
        cm = ContextManager()
        ctx = cm.snapshot("把灯调暖")
        self.assertEqual(ctx.history[-1]["content"], "把灯调暖")
        self.assertEqual(cm.stats()["turns"], 0)      # 还没落库，重试不会重复

    def test_trimming_keeps_recent_turns(self):
        cm = ContextManager(max_turns=2)
        for i in range(10):
            cm.note_utterance(f"用户第{i}句")
            cm.note_reply(f"回答第{i}句")
        msgs = cm.messages()
        dialog = [m for m in msgs if m["role"] in ("user", "assistant")]
        self.assertLessEqual(len(dialog), 4)
        self.assertTrue(any("摘要" in m["content"] for m in msgs if m["role"] == "system"))
        self.assertIn("用户第9句", "".join(m["content"] for m in dialog))

    def test_char_budget_enforced(self):
        cm = ContextManager(max_turns=99, max_chars=600)
        for i in range(40):
            cm.note_utterance("很长的一句话" * 10)
            cm.note_reply("嗯" * 50)
        total = sum(len(m["content"]) for m in cm.messages())
        self.assertLess(total, 2000)                  # 摘要本身有 400 字上限


class TestActionsAndMemory(unittest.TestCase):
    def test_action_backfilled_into_prompt(self):
        cm = ContextManager()
        cm.note_action("light.set", {"brightness": 80}, ok=True, detail="已下发")
        self.assertIn("light.set(brightness=80) → 成功", cm.messages()[0]["content"])

    def test_failed_action_marked(self):
        cm = ContextManager()
        cm.note_action("arm.point_at", {"target": "杯子"}, ok=False, detail="没看到")
        self.assertIn("失败", cm.messages()[0]["content"])

    def test_only_last_three_actions_kept(self):
        cm = ContextManager(max_actions=3)
        for i in range(6):
            cm.note_action(f"t{i}", {}, ok=True)
        text = cm.messages()[0]["content"]
        self.assertNotIn("t2(", text)
        self.assertIn("t5(", text)

    def test_memory_roundtrip(self):
        cm = ContextManager()
        cm.remember("主人", "小明")
        self.assertEqual(cm.recall("主人"), "小明")
        self.assertEqual(cm.recall("不存在", "默认"), "默认")

    def test_memory_evicted_by_lru(self):
        cm = ContextManager(memory_size=2)
        cm.remember("a", "1")
        cm.remember("b", "2")
        cm.remember("c", "3")
        self.assertEqual(cm.recall("a"), "")
        self.assertEqual(cm.recall("c"), "3")


class TestBrainContract(unittest.TestCase):
    def test_api_name_maps_back_to_dotted_tool(self):
        self.assertEqual(api_name_to_tool("arm_point_at"), "arm.point_at")
        self.assertEqual(api_name_to_tool("light_preset"), "light.preset")
        self.assertEqual(api_name_to_tool("未知"), "未知")

    def test_stub_brain_matches_keyword(self):
        plan = StubBrain().handle("亮一点", ContextManager().snapshot("亮一点"))
        self.assertEqual(plan.calls[0].name, "light.set")
        self.assertEqual(plan.calls[0].args["brightness"], 80)

    def test_fallback_degrades_once(self):
        class Boom:
            def __init__(self):
                self.calls = 0

            def handle(self, u, c):
                self.calls += 1
                raise BrainUnavailable("没网")

        boom = Boom()
        fb = FallbackBrain(primary=boom, fallback=StubBrain())
        p1 = fb.handle("亮一点", ContextManager().snapshot("亮一点"))
        p2 = fb.handle("暗一点", ContextManager().snapshot("暗一点"))
        self.assertTrue(fb.degraded)
        self.assertIn("没网", fb.last_error)
        self.assertEqual(boom.calls, 1)               # 降级后不再反复打云端
        self.assertEqual(p1.calls[0].name, "light.set")
        self.assertEqual(p2.calls[0].args["brightness"], 30)
        fb.reset()
        self.assertFalse(fb.degraded)

    def test_render_system_prompt_is_pure(self):
        cm = ContextManager()
        cm.update_world(mode="alert")
        text = render_system_prompt("人格", cm.state, [], {})
        self.assertIn("人格", text)
        self.assertIn("模式=alert", text)


class TestRuntimeDispatch(unittest.TestCase):
    """离线跑整轮，验证「记录→快照→决策→执行→回填」这条链真的闭合。"""

    def test_offline_round_trip(self):
        from lamp_host.runtime import Runtime

        rt = Runtime({"brain": {}}, with_panel=False, stub_brain=True,
                     connect_device=False)
        plan = rt.on_utterance("亮一点")
        self.assertEqual(plan.reply, "好的，调亮了。")
        self.assertEqual(rt.ctx.stats()["actions"], 1)
        prompt = rt.ctx.messages()[0]["content"]
        self.assertIn("light.set", prompt)
        self.assertIn("离线模式", prompt)              # 工具结果如实回填

    def test_vision_find_uses_world_state(self):
        from lamp_host.runtime import Runtime

        rt = Runtime({"brain": {}}, with_panel=False, stub_brain=True,
                     connect_device=False)
        rt.ctx.set_objects([{"name": "杯子", "x": 10, "y": 2, "z": 0}])
        ok, detail = rt._dispatch("vision.find", {"item": "杯"})
        self.assertTrue(ok)
        self.assertIn("10", detail)

    def test_unknown_tool_reports_failure(self):
        from lamp_host.runtime import Runtime

        rt = Runtime({"brain": {}}, with_panel=False, stub_brain=True,
                     connect_device=False)
        ok, detail = rt._dispatch("nope", {})
        self.assertFalse(ok)

    def test_incomplete_arm_target_is_not_filled_in(self):
        from unittest.mock import Mock

        from lamp_host.runtime import Runtime

        rt = Runtime({}, with_panel=False, connect_device=False)
        rt.link = Mock()
        ok, detail = rt._dispatch("arm.point_at", {"x": 15, "y": 0})
        self.assertFalse(ok)
        self.assertIn("完整", detail)
        rt.link.pose.assert_not_called()

    def test_empty_tool_reply_gets_human_confirmation(self):
        """模型只调工具不写正文时，面板和语音不能出现空白，要按结果补一句确认。"""
        from unittest.mock import Mock

        from lamp_host.brain.brain import ToolCall
        from lamp_host.runtime import Runtime

        rt = Runtime({}, with_panel=False, connect_device=False)
        rt.brain.primary = Mock()
        rt.brain.primary.handle.return_value = Plan(
            calls=[ToolCall("arm.action", {"name": "nod"})], reply="")
        plan = rt.on_utterance("点个头")
        self.assertEqual(plan.reply, "好，我点个头。")
        self.assertNotIn("✓", plan.reply)
        self.assertIn("arm.action", rt.ctx.messages()[0]["content"])

    def test_direct_action_word_bypasses_cloud_and_context(self):
        from lamp_host.brain.brain import match_action_command
        from lamp_host.brain.llm import DashScopeBrain

        brain = DashScopeBrain({"api_key": "sk-test", "base_url": "https://dashscope.aliyuncs.com/compatible-mode/v1"})
        # 明确的动作词直接映射固件动作名，不需要联网
        for text, expected in (("点个头", "nod"), ("你现在动一下", "nod"),
                               ("能动一下吗？", "nod"), ("摇摇头", "shake"),
                               ("向左看", "look_l"), ("向右看", "look_r"),
                               ("回待机位", "home"), ("打个招呼", "greet")):
            self.assertEqual(match_action_command(text), expected, text)
        for text in ("不要动一下", "点头是什么意思", "把灯开到百分之三十", "你好"):
            self.assertIsNone(match_action_command(text), text)
        plan = brain.handle("你现在动一下", ContextManager().snapshot("你现在动一下"))
        self.assertEqual(plan.calls[0].name, "arm.action")
        self.assertEqual(plan.calls[0].args["name"], "nod")
        self.assertIn("点个头", plan.reply)

    def test_bus_no_reply_blocks_fake_success(self):
        from unittest.mock import Mock

        from lamp_host.brain.brain import Plan, ToolCall
        from lamp_host.runtime import Runtime

        rt = Runtime({}, with_panel=False, connect_device=False)
        rt.link = Mock()
        rt.link.servo_bus_alive.return_value = (False, "舵机总线无回包")
        rt.brain.primary = Mock()
        rt.brain.primary.handle.return_value = Plan(
            calls=[ToolCall("arm.action", {"name": "nod"})], reply="好，我点个头。")
        plan = rt.on_utterance("点个头")
        rt.link.action.assert_not_called()
        self.assertIn("没办成", plan.reply)
        self.assertIn("舵机总线无回包", plan.reply)

    def test_unknown_arm_action_is_rejected_before_device(self):
        from unittest.mock import Mock

        from lamp_host.runtime import Runtime

        rt = Runtime({}, with_panel=False, connect_device=False)
        rt.link = Mock()
        ok, detail = rt._dispatch("arm.action", {"name": "wave"})
        self.assertFalse(ok)
        self.assertIn("未知动作", detail)
        rt.link.action.assert_not_called()

    def test_voice_turn_is_announced_to_listeners(self):
        from lamp_host.runtime import Runtime

        rt = Runtime({"brain": {}}, with_panel=False, stub_brain=True,
                     connect_device=False)
        seen = []
        rt.subscribe_turn(seen.append)
        plan = rt.on_voice_utterance("亮一点")
        self.assertEqual(plan.reply, "好的，调亮了。")
        self.assertEqual(len(seen), 1)
        turn = seen[0]
        self.assertEqual(turn["source"], "voice")
        self.assertEqual(turn["text"], "亮一点")
        self.assertEqual(turn["reply"], "好的，调亮了。")
        self.assertEqual(turn["actions"][0]["name"], "light.set")
        self.assertIn("line", turn["actions"][0])
        self.assertEqual(plan._turn["source"], "voice")
        self.assertEqual(plan._turn["reply"], "好的，调亮了。")

    def test_tool_result_enters_context_but_reply_stays_model_words(self):
        """工具结果回填上下文，回复保持模型原话。

        曾经的做法是把 reply 直接替换成 "✓ light.set: ..." 回执，TTS 会把它念出来。
        所以这里两头都盯住：上下文里必须有执行结果，回复里必须没有。
        """
        from unittest.mock import Mock

        from lamp_host.brain.brain import ToolCall
        from lamp_host.runtime import Runtime

        rt = Runtime({}, with_panel=False, connect_device=False)
        rt.brain.primary = Mock()
        rt.brain.primary.handle.return_value = Plan(
            calls=[ToolCall("light.set", {"brightness": 40})], reply="已经调好了",
        )
        plan = rt.on_utterance("亮度调到40%")
        self.assertEqual(plan.reply, "已经调好了")
        self.assertNotIn("✓", plan.reply)
        self.assertIn("light.set", rt.ctx.messages()[0]["content"])

        rt.brain.primary.handle.return_value = Plan(reply="在的")
        self.assertEqual(rt.on_utterance("在吗").reply, "在的")


if __name__ == "__main__":
    unittest.main()
