"""Find the controller's model and config assets in the package share or the source config directory."""
import os
from typing import Optional, Tuple


def resolve_config_asset(
    configured_path: str,
    default_filename: str,
    search_dirs: Optional[list[str]] = None,
) -> str:
    """Resolve an explicit asset path or filename in package config directories without silent sim fallback."""
    if search_dirs is None:
        search_dirs = []
        try:
            from ament_index_python.packages import get_package_share_directory
            search_dirs.append(os.path.join(get_package_share_directory("disaster_recovery"), "config"))
        except Exception:
            pass
        mod_dir = os.path.dirname(os.path.abspath(__file__))
        search_dirs.append(os.path.abspath(os.path.join(mod_dir, "..", "config")))

    req = (configured_path or "").strip()
    if req:
        if os.path.exists(req):
            return req
        if not os.path.isabs(req):
            for cfg_dir in search_dirs:
                cand = os.path.join(cfg_dir, req)
                if os.path.exists(cand):
                    return cand
        return ""

    for cfg_dir in search_dirs:
        cand = os.path.join(cfg_dir, default_filename)
        if os.path.exists(cand):
            return cand
    return ""


def resolve_semantic_rl_asset(
    semantic_onnx_path: str,
    fallback_onnx_path: str = "",
    default_semantic_filename: str = "sim_policy_student_semantic_v3.onnx",
    default_fallback_filename: str = "sim_policy_student.onnx",
    search_dirs: Optional[list[str]] = None,
) -> Tuple[str, bool]:
    """
    Resolve Phase 3 3-channel semantic ONNX model path, falling back gracefully to
    the Phase 2-B 1-channel ONNX model if the semantic model is not yet present.
    Returns (resolved_path, is_semantic_model).
    """
    req_sem = (semantic_onnx_path or "").strip()
    if req_sem:
        sem_resolved = resolve_config_asset(req_sem, default_semantic_filename, search_dirs=search_dirs)
        if sem_resolved:
            return sem_resolved, True
    else:
        base_hint = (fallback_onnx_path or "").strip()
        inferred_default = default_semantic_filename
        if "real_tb3" in os.path.basename(base_hint):
            inferred_default = "real_tb3_policy_student_semantic_v3.onnx"
        sem_resolved = resolve_config_asset("", inferred_default, search_dirs=search_dirs)
        if sem_resolved:
            return sem_resolved, True

    fb_resolved = resolve_config_asset(fallback_onnx_path, default_fallback_filename, search_dirs=search_dirs)
    return fb_resolved, False
