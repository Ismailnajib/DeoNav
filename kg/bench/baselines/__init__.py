"""Published-method baselines for the DeoNav benchmark (one folder per method).

Run with run.py: in config.yaml, mode: [onto_llm, llm_copilot, roboguard]. The value of the "mode" column of the
results is the mode name.

    mode         folder           paper
    onto_llm     onto_llm_tamp/   Onto-LLM-TAMP (Robotics and Autonomous Systems, 2026)
    llm_copilot  llm_copilot/     LiDAR Copilot (IROS 2025) + MoMa-LLM graph encoding (IEEE RA-L, 2024)
    roboguard    roboguard/       RoboGuard (IEEE RA-L, 2026)
"""
from . import common
from .llm_copilot import method as llm_copilot
from .onto_llm_tamp import method as onto_llm_tamp
from .roboguard import method as roboguard

METHODS = {m.MODE: m for m in (onto_llm_tamp, llm_copilot, roboguard)}
