"""Which arm firmware is on the Teensy, and may the arm touch the patient with it.

smm_pijat is written for Robot-ARM-Firmware-main, PlatformIO env teensy41_massage
(src/main_67.2_massage.cpp): load cell commands FQ/FT/FK/FW/FL and the force stop
inside the motor loops (flag EF). Other builds answer HO with another version,
e.g. Robot-ARM-Firmware-program_v2 (main_program.cpp) reports "6.7.1", has a
different load cell protocol and no force stop during ML/RJ moves. With such a
firmware the arm may still move in the air (dry-run), never in contact.
"""

import json
from typing import Optional, Tuple

REQUIRED_FIRMWARE = "6.7.2-massage"
UPLOAD_HINT = ("upload firmware dari Robot-ARM-Firmware-main: "
               "pio run -e teensy41_massage -t upload --upload-port /dev/ttyACM0")


def firmware_version(hello: Optional[str]) -> str:
    """FirmwareVersion from the HO reply (JSON); the raw text when it is not JSON."""
    if not hello or hello.strip() == "EB":     # E-stop reply, not a version
        return ""
    try:
        return str(json.loads(hello).get("FirmwareVersion", "")).strip()
    except (ValueError, AttributeError):
        return hello.strip()


def is_massage_firmware(version: str, required: str = REQUIRED_FIRMWARE) -> bool:
    return required in (version or "")


def contact_allowed(version: str, force_enabled: bool, scale_counts_per_gram: float,
                    required: str = REQUIRED_FIRMWARE) -> Tuple[bool, str]:
    """(allowed, reason) for a session that touches the body (dry_run = false)."""
    if not is_massage_firmware(version, required):
        shown = version or "tidak diketahui"
        return False, (f"firmware lengan '{shown}' bukan {required}: tidak ada load cell dan force stop "
                       f"saat bergerak; {UPLOAD_HINT}")
    if not force_enabled:
        return False, "load cell tidak aktif (load_cell.enabled / force_source di konfigurasi)"
    if not scale_counts_per_gram:
        return False, "load cell belum dikalibrasi (scale_counts_per_gram = 0 di ar4_robot_params.yaml)"
    return True, ""
