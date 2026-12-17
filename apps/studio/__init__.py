"""Alicia-M v1.2 实验室上位机与统一底层控制工程包（仿真 + 真机统一架构）。"""

__all__ = ["AliciaControlPack"]


def __getattr__(name: str):
    if name == "AliciaControlPack":
        from studio.robot_pack import AliciaControlPack

        return AliciaControlPack
    raise AttributeError(f"module 'studio' has no attribute {name!r}")
