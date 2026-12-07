"""I3：大模型控制层。

对外只需要认识四样东西：

* ``ContextManager`` —— 上下文管家，runtime 每轮问它要快照；
* ``Context`` / ``Plan`` / ``ToolCall`` —— 三个数据结构，跨模块契约；
* ``StubBrain`` —— 本地规则，没网也能跑；
* ``DashScopeBrain`` —— 真云端（qwen-plus），外面通常套一层 ``FallbackBrain``。
"""
from .brain import (  # noqa: F401
    API_NAME_MAP,
    TOOL_SCHEMAS,
    TOOLS,
    Plan,
    StubBrain,
    ToolCall,
    api_name_to_tool,
)
from .context import (  # noqa: F401
    DEFAULT_PERSONA,
    ActionRecord,
    Context,
    ContextManager,
    WorldState,
    render_system_prompt,
)
from .llm import BrainUnavailable, DashScopeBrain, FallbackBrain  # noqa: F401

__all__ = [
    "API_NAME_MAP", "TOOL_SCHEMAS", "TOOLS", "ActionRecord", "BrainUnavailable",
    "Context", "ContextManager", "DEFAULT_PERSONA", "DashScopeBrain",
    "FallbackBrain", "Plan", "StubBrain", "ToolCall", "WorldState",
    "api_name_to_tool", "render_system_prompt",
]
