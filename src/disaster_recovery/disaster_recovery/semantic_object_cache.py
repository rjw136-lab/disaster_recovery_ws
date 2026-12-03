"""Onboard cache of semantic objects from /semantic_map/cached_objects and locally detected gas hazards."""
import json
import math
from typing import Any, Dict, List, Optional, Tuple, cast

from disaster_recovery.recovery_math import normalize_angle


class SemanticObjectCache:
    """
    Lightweight onboard semantic cache for RPi 4 / recovery_controller.
    Stores verified permanent objects received on /semantic_map/cached_objects (in odom frame)
    and locally triggered gas hazards (/gas/level >= gas_threshold) so Ch 1 (low-lying obstacles)
    and Ch 2 (gas hazard & survivor protection zones) persist across communication loss.
    """

    CH2_CLASSES = frozenset({"person", "gas_hazard", "audio_distress"})

    def __init__(
        self,
        dedup_radius_m: float = 0.45,
        default_ch1_radius_m: float = 0.22,
        default_ch2_radius_m: float = 0.55,
    ):
        self.dedup_radius_m = float(dedup_radius_m)
        self.default_ch1_radius_m = float(default_ch1_radius_m)
        self.default_ch2_radius_m = float(default_ch2_radius_m)
        self._entries: List[Dict[str, Any]] = []

    def clear(self) -> None:
        self._entries.clear()

    def __len__(self) -> int:
        return len(self._entries)

    @classmethod
    def infer_channel(cls, class_name: str, explicit_channel: Optional[int] = None) -> int:
        if explicit_channel in (1, 2):
            return int(explicit_channel)
        norm = str(class_name or "").strip().lower()
        return 2 if norm in cls.CH2_CLASSES else 1

    @classmethod
    def _dedup_group(cls, class_name: str, channel: int) -> str:
        """Separate Ch2 deduplication by semantic class group so GAS_HAZARD and person/AUDIO_DISTRESS never overwrite
        each other."""
        if int(channel) != 2:
            return "ch1"
        norm = str(class_name or "").strip().lower()
        if "gas" in norm:
            return "gas_hazard"
        if norm == "person":
            return "person"
        if "audio" in norm or "distress" in norm:
            return "audio_distress"
        return norm or "ch2_other"

    @classmethod
    def is_gas_hazard_class(cls, class_name: str) -> bool:
        return cls._dedup_group(class_name, 2) == "gas_hazard"

    def upsert_object(
        self,
        class_name: str,
        x: float,
        y: float,
        radius: Optional[float] = None,
        channel: Optional[int] = None,
        conf: float = 1.0,
        low_confidence: bool = False,
        marker_id: Optional[int] = None,
        update_position: bool = True,
        local_mq2: bool = False,
    ) -> Dict[str, Any]:
        if not (math.isfinite(x) and math.isfinite(y)):
            return {}
        ch = self.infer_channel(class_name, channel)
        default_r = self.default_ch2_radius_m if ch == 2 else self.default_ch1_radius_m
        r_val = float(radius) if (radius is not None and math.isfinite(radius) and radius > 0.0) else default_r
        cls_str = str(class_name or ("GAS_HAZARD" if ch == 2 else "obstacle"))
        grp = self._dedup_group(cls_str, ch)
        is_local_flag = bool(local_mq2) and (grp == "gas_hazard")

        # 1. Match by explicit marker_id when non-negative, same channel, and same class group
        if marker_id is not None and int(marker_id) >= 0:
            mid = int(marker_id)
            for entry in self._entries:
                if (
                    entry.get("marker_id") == mid
                    and entry.get("channel") == ch
                    and self._dedup_group(entry.get("class_name", ""), ch) == grp
                ):
                    entry["class_name"] = cls_str
                    if update_position:
                        entry["x"] = float(x)
                        entry["y"] = float(y)
                    entry["radius"] = float(r_val)
                    entry["conf"] = float(conf)
                    entry["low_confidence"] = bool(low_confidence)
                    entry["local_mq2"] = bool(entry.get("local_mq2", False) or is_local_flag)
                    return entry

        # 2. Spatial deduplication within dedup_radius_m on same channel AND same class group
        for entry in self._entries:
            if (
                entry.get("channel") == ch
                and self._dedup_group(entry.get("class_name", ""), ch) == grp
            ):
                dist = math.hypot(float(x) - float(entry["x"]), float(y) - float(entry["y"]))
                if dist <= self.dedup_radius_m:
                    entry["class_name"] = cls_str
                    if update_position:
                        entry["x"] = 0.5 * (float(entry["x"]) + float(x))
                        entry["y"] = 0.5 * (float(entry["y"]) + float(y))
                    entry["radius"] = max(float(entry["radius"]), float(r_val))
                    entry["conf"] = max(float(entry.get("conf", 0.5)), float(conf))
                    entry["low_confidence"] = bool(entry.get("low_confidence", False) and low_confidence)
                    entry["local_mq2"] = bool(entry.get("local_mq2", False) or is_local_flag)
                    if marker_id is not None and int(marker_id) >= 0:
                        entry["marker_id"] = int(marker_id)
                    return entry

        new_entry = {
            "marker_id": int(marker_id) if (marker_id is not None and int(marker_id) >= 0) else None,
            "class_name": cls_str,
            "x": float(x),
            "y": float(y),
            "radius": float(r_val),
            "channel": int(ch),
            "conf": float(conf),
            "low_confidence": bool(low_confidence),
            "local_mq2": is_local_flag,
        }
        self._entries.append(new_entry)
        return new_entry

    def sync_icp_correction(
        self,
        old_corr: Tuple[float, float, float],
        new_corr: Tuple[float, float, float],
    ) -> None:
        """Transform all cached Ch1/Ch2 world coordinates by delta_T = T_new * T_old^-1 on ICP updates."""
        ox, oy, oth = float(old_corr[0]), float(old_corr[1]), float(old_corr[2])
        nx, ny, nth = float(new_corr[0]), float(new_corr[1]), float(new_corr[2])
        d_th = normalize_angle(nth - oth)
        c_d = math.cos(d_th)
        s_d = math.sin(d_th)
        d_tx = nx - (c_d * ox - s_d * oy)
        d_ty = ny - (s_d * ox + c_d * oy)
        for entry in self._entries:
            ex = float(entry["x"])
            ey = float(entry["y"])
            entry["x"] = d_tx + c_d * ex - s_d * ey
            entry["y"] = d_ty + s_d * ex + c_d * ey

    def update_from_json(
        self,
        json_str: str,
        corr_se2: Optional[Tuple[float, float, float]] = None,
        logger=None,
    ) -> int:
        """
        Parse and upsert semantic objects from JSON.
        Coordinate policy:
          - frame_id in ('odom', '/odom', ''): coordinates are in raw odom frame and transformed by corr_se2.
          - Any other frame_id (e.g. 'map'): coordinates are stored verbatim without corr_se2 transform and a
            warning is logged.
        """
        if not json_str:
            return 0
        try:
            payload = json.loads(json_str)
        except Exception:
            return 0
        if not isinstance(payload, dict):
            return 0
        objects = payload.get("objects", [])
        if not isinstance(objects, list):
            return 0

        frame_id = str(payload.get("frame_id", "odom") or "odom").strip().lower()
        is_odom_frame = frame_id in ("odom", "/odom", "")
        if not is_odom_frame:
            msg_warn = (
                f"[SemanticObjectCache] Received non-odom frame_id='{frame_id}'; "
                "storing coordinates verbatim without corr_se2 transform."
            )
            if logger is not None:
                logger.warn(msg_warn)
            else:
                import logging
                logging.getLogger(__name__).warning(msg_warn)
        apply_corr = (corr_se2 is not None) and is_odom_frame
        if apply_corr:
            corr_xyth = cast(Tuple[float, float, float], corr_se2)  # apply_corr implies corr_se2 is not None
            cx_c, cy_c, th_c = float(corr_xyth[0]), float(corr_xyth[1]), float(corr_xyth[2])
            cos_c = math.cos(th_c)
            sin_c = math.sin(th_c)

        count = 0
        for obj in objects:
            if not isinstance(obj, dict):
                continue
            try:
                ox = float(obj["x"])
                oy = float(obj["y"])
            except (KeyError, TypeError, ValueError):
                continue
            if apply_corr:
                ox, oy = (
                    cx_c + ox * cos_c - oy * sin_c,
                    cy_c + ox * sin_c + oy * cos_c,
                )
            cls_name = str(obj.get("class_name", "obstacle"))
            raw_ch = obj.get("channel", None)
            ch = int(raw_ch) if raw_ch in (1, 2) else None
            raw_r = obj.get("radius", None)
            rad = float(raw_r) if raw_r is not None else None
            conf = float(obj.get("conf", 1.0))
            low_conf = bool(obj.get("low_confidence", False))
            raw_mid = obj.get("marker_id", None)
            mid = int(raw_mid) if isinstance(raw_mid, (int, float)) else None
            self.upsert_object(
                class_name=cls_name,
                x=ox,
                y=oy,
                radius=rad,
                channel=ch,
                conf=conf,
                low_confidence=low_conf,
                marker_id=mid,
            )
            count += 1
        return count

    def record_local_gas_hazard(
        self,
        x: float,
        y: float,
        gas_level: float = 1.0,
        radius: Optional[float] = None,
    ) -> Dict[str, Any]:
        # Keep existing gas anchor fixed during 20 Hz updates (prevents dragging gas cloud with robot motion)
        return self.upsert_object(
            class_name="GAS_HAZARD",
            x=float(x),
            y=float(y),
            radius=float(radius) if radius is not None else self.default_ch2_radius_m,
            channel=2,
            conf=min(1.0, max(0.5, float(gas_level))),
            low_confidence=False,
            update_position=False,
            local_mq2=True,
        )

    def get_channel_tuples(
        self,
    ) -> Tuple[List[Tuple[float, float, float]], List[Tuple[float, float, float]]]:
        """Return (ch1_obstacles, ch2_hazards) as lists of (x, y, radius) in odom frame."""
        ch1: List[Tuple[float, float, float]] = []
        ch2: List[Tuple[float, float, float]] = []
        for entry in self._entries:
            tup = (float(entry["x"]), float(entry["y"]), float(entry["radius"]))
            if int(entry.get("channel", 1)) == 2:
                ch2.append(tup)
            else:
                ch1.append(tup)
        return ch1, ch2

    def get_cbf_channel_tuples(
        self,
    ) -> Tuple[List[Tuple[float, float, float]], List[Tuple[float, float, float, bool, bool]]]:
        """
        Return (ch1_obstacles, ch2_cbf_hazards) for DiscreteSoftCBFShield.
        Each Ch2 item is (x, y, radius, allow_mq2_escape, is_local_mq2) where
        allow_mq2_escape is True ONLY for GAS_HAZARD (False for person/AUDIO_DISTRESS).
        """
        ch1: List[Tuple[float, float, float]] = []
        ch2: List[Tuple[float, float, float, bool, bool]] = []
        for entry in self._entries:
            if int(entry.get("channel", 1)) == 2:
                is_gas = self.is_gas_hazard_class(entry.get("class_name", ""))
                is_local = bool(entry.get("local_mq2", False)) and is_gas
                ch2.append((float(entry["x"]), float(entry["y"]), float(entry["radius"]), is_gas, is_local))
            else:
                ch1.append((float(entry["x"]), float(entry["y"]), float(entry["radius"])))
        return ch1, ch2
