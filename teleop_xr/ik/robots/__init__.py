def __getattr__(name: str):
    if name == "UnitreeH1Robot":
        from teleop_xr.ik.robots.h1_2 import UnitreeH1Robot
        return UnitreeH1Robot
    if name == "SO101Robot":
        from teleop_xr.ik.robots.so101 import SO101Robot
        return SO101Robot
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")

__all__ = ["UnitreeH1Robot", "SO101Robot"]
