#!/usr/bin/env python3
"""Write a deterministic manifest for one effective firmware build."""

from __future__ import annotations

import argparse
import hashlib
import json
import pathlib
import re
import shlex
import shutil
import subprocess


GYRO_RINGDOWN_GUARD_DWELL_US = 160_000
DEPLOYABLE_ARTIFACT_ROLE = "PRODUCTION"
VARIANT_ROLES = {"": DEPLOYABLE_ARTIFACT_ROLE, "profile/": "PROFILE",
                 "experiment/": "EXPERIMENT", "experiment/profile/": "EXPERIMENT"}
ANALYSIS_ARTIFACT_ROLE = "ANALYSIS_ONLY_NOT_FLASHABLE"
CORDIC_HIL_ARTIFACT_ROLE = "NONCANONICAL_CORDIC_HIL_IMG"
FRAME_QUALIFICATION = "PRODUCTION"
BOARD_FRAME_CONFIGURATIONS: dict[str, dict[str, object]] = {
    "BSS10_A01_E001_REV07": {
        "board_profile": "BSS10_A01_E001_REV07",
        "body": "FLU",
        "world": "ENU",
        "quaternion": "Hamilton_scalar_first_q_WB",
        "raw_fifo_frame": "SENSOR_NATIVE",
        "calibration_frame": "SENSOR_NATIVE",
        "sensor_to_body": [[0, 0, -1], [-1, 0, 0], [0, 1, 0]],
        "transform_id": 0x00020007,
        "transform_name": "REV07_ICM42688_TO_FLU_V2",
        "qualification": FRAME_QUALIFICATION,
    },
}
BOARD_SENSOR_CLOCK_DEFAULTS = {"BSS10_A01_E001_REV07": 1}
BOARD_IMU_PIN9_ROUTES: dict[str, dict[str, object]] = {
    "BSS10_A01_E001_REV07": {
        "board_routed": True,
        "mcu_gpio": "PA8",
        "exti_line": None,
        "timer_output": "TIM1_CH1_AF1",
        "supports_sensor_clkin_32000hz": True,
        "supports_int2_fifo_full": False,
    },
}


def artifact_role_for_build(
    lto: int,
    *,
    variant: str,
    has_production_estimator: bool,
    stm32_cordic_math: int,
    stm32c5_cordic_hil: int,
) -> tuple[str, bool]:
    """Derive flash policy from optimization and the estimator math backend."""
    if variant not in VARIANT_ROLES:
        raise ValueError("invalid application variant")
    if lto not in (0, 1):
        raise ValueError("LTO must be 0 or 1")
    if type(has_production_estimator) is not bool:
        raise ValueError("production-estimator selection must be boolean")
    if stm32_cordic_math not in (0, 1):
        raise ValueError("STM32C5_CORDIC_MATH selection must be 0 or 1")
    if stm32c5_cordic_hil not in (0, 1):
        raise ValueError("STM32C5_CORDIC_HIL selection must be 0 or 1")
    if stm32c5_cordic_hil == 1:
        if stm32_cordic_math != 1:
            raise ValueError(
                "STM32C5_CORDIC_HIL requires STM32C5_CORDIC_MATH"
            )
        return CORDIC_HIL_ARTIFACT_ROLE, False
    if not lto or (has_production_estimator and not stm32_cordic_math):
        return ANALYSIS_ARTIFACT_ROLE, False
    return VARIANT_ROLES[variant], True


def artifact_policy_matches_document(document: dict[str, object]) -> bool:
    """Return whether a digest-bearing build document advertises its true role."""

    lto = document.get("lto")
    variant = document.get("variant")
    if not isinstance(variant, str):
        return False
    features = document.get("features")
    if type(lto) is not int or not isinstance(features, dict):
        return False
    imu_debug_stream = features.get("imu_debug_stream")
    stm32_cordic_math = features.get("stm32_cordic_math")
    stm32c5_cordic_hil = features.get("stm32c5_cordic_hil")
    if (
        type(imu_debug_stream) is not int
        or type(stm32_cordic_math) is not int
        or type(stm32c5_cordic_hil) is not int
        or imu_debug_stream not in (0, 1)
    ):
        return False
    try:
        expected_role, expected_flashable = artifact_role_for_build(
            lto,
            variant=variant,
            has_production_estimator=imu_debug_stream == 0,
            stm32_cordic_math=stm32_cordic_math,
            stm32c5_cordic_hil=stm32c5_cordic_hil,
        )
    except ValueError:
        return False
    return (
        document.get("artifact_role") == expected_role
        and document.get("flashable") is expected_flashable
    )


def sha256_bytes(value: bytes) -> str:
    return hashlib.sha256(value).hexdigest()


def sha256_file(path: pathlib.Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def split_command(value: str) -> list[str]:
    result = shlex.split(value)
    if not result:
        raise ValueError("compiler command is empty")
    return result


def compiler_identity(command: str) -> dict[str, str]:
    arguments = split_command(command)
    executable = shutil.which(arguments[0])
    if executable is None:
        raise FileNotFoundError(f"compiler not found: {arguments[0]}")
    executable_path = pathlib.Path(executable).resolve()
    version = subprocess.run(
        [*arguments, "--version"],
        check=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    ).stdout.strip()
    return {
        "command": command,
        "executable": str(executable_path),
        "executable_sha256": sha256_file(executable_path),
        "version": version,
    }


def token_list(value: str) -> list[str]:
    return shlex.split(value)


def effective_integer_definition(
    definitions: list[str],
    *,
    argument: str,
    macro: str,
    allowed: tuple[int, ...],
) -> int:
    try:
        value = int(argument, 10)
    except ValueError as exc:
        raise ValueError(f"{macro} selection is not an integer") from exc
    if value not in allowed or argument != str(value):
        choices = ", ".join(str(choice) for choice in allowed)
        raise ValueError(f"{macro} selection must be one of: {choices}")
    expected = f"-D{macro}={value}"
    selected = [
        definition
        for definition in definitions
        if definition.startswith(f"-D{macro}=")
    ]
    if selected != [expected]:
        raise ValueError(
            f"{macro} manifest selection does not match its one effective "
            "definition"
        )
    return value


def normalize_generated_output_paths(
    value: str,
    *,
    output: pathlib.Path,
    header_output: pathlib.Path,
) -> str:
    """Remove non-semantic artifact-directory names from recorded commands."""
    replacements = {
        str(output.parent): "${BUILD_DIR}",
        str(header_output.parent): "${BUILD_DIR}",
    }
    try:
        replacements[str(output.parent.resolve())] = "${BUILD_DIR}"
        replacements[str(header_output.parent.resolve())] = "${BUILD_DIR}"
    except OSError:
        pass
    normalized = value
    for path in sorted(replacements, key=len, reverse=True):
        if path:
            normalized = normalized.replace(path, replacements[path])
    return normalized


def canonical_payload_bytes(payload: dict[str, object]) -> bytes:
    return json.dumps(
        payload,
        sort_keys=True,
        separators=(",", ":"),
        ensure_ascii=True,
    ).encode("utf-8")


def frame_document(args: argparse.Namespace) -> dict[str, object]:
    try:
        transform_id = int(args.frame_transform_id, 0)
        matrix = json.loads(args.sensor_to_body_matrix)
    except (TypeError, ValueError, json.JSONDecodeError) as exc:
        raise ValueError("invalid sensor-to-body frame metadata") from exc
    if not (0 < transform_id <= 0xFFFFFFFF):
        raise ValueError("frame transform ID is outside uint32")
    if re.fullmatch(r"[A-Z0-9_]{1,63}", args.frame_transform_name) is None:
        raise ValueError("invalid frame transform name")
    if args.frame_qualification != FRAME_QUALIFICATION:
        raise ValueError("invalid frame qualification state")
    if (
        not isinstance(matrix, list)
        or len(matrix) != 3
        or any(not isinstance(row, list) or len(row) != 3 for row in matrix)
        or any(
            type(value) is not int or value not in (-1, 0, 1)
            for row in matrix
            for value in row
        )
    ):
        raise ValueError("sensor-to-body matrix is not signed 3x3")
    if any(sum(value != 0 for value in row) != 1 for row in matrix):
        raise ValueError("sensor-to-body matrix rows are not unit axes")
    if any(
        sum(matrix[row][column] != 0 for row in range(3)) != 1
        for column in range(3)
    ):
        raise ValueError("sensor-to-body matrix columns are not unit axes")
    determinant = (
        matrix[0][0]
        * (matrix[1][1] * matrix[2][2] - matrix[1][2] * matrix[2][1])
        - matrix[0][1]
        * (matrix[1][0] * matrix[2][2] - matrix[1][2] * matrix[2][0])
        + matrix[0][2]
        * (matrix[1][0] * matrix[2][1] - matrix[1][1] * matrix[2][0])
    )
    if determinant != 1:
        raise ValueError("sensor-to-body matrix is not a proper rotation")
    frame = {
        "board_profile": args.board_profile,
        "body": "FLU",
        "world": "ENU",
        "quaternion": "Hamilton_scalar_first_q_WB",
        "raw_fifo_frame": "SENSOR_NATIVE",
        "calibration_frame": "SENSOR_NATIVE",
        "sensor_to_body": matrix,
        "transform_id": transform_id,
        "transform_name": args.frame_transform_name,
        "qualification": args.frame_qualification,
    }
    expected = BOARD_FRAME_CONFIGURATIONS.get(args.board_profile)
    if expected is None:
        raise ValueError("frame metadata names an unsupported board profile")
    if frame != expected:
        raise ValueError(
            "sensor-to-body frame metadata is not the exact released-board "
            "tuple"
        )
    return frame


def sensor_clock_document(
    args: argparse.Namespace,
    definitions: list[str],
) -> dict[str, object]:
    sensor_clkin_32000hz = effective_integer_definition(
        definitions,
        argument=args.sensor_clkin_32000hz,
        macro="ICM42688_USE_CLKIN_32KHZ",
        allowed=(0, 1),
    )
    default = BOARD_SENSOR_CLOCK_DEFAULTS.get(args.board_profile)
    if default is None:
        raise ValueError("sensor clock names an unsupported board profile")
    if sensor_clkin_32000hz and args.board_profile != "BSS10_A01_E001_REV07":
        raise ValueError("selected board does not route 32 kHz sensor CLKIN")

    if sensor_clkin_32000hz:
        return {
            "source": "external_clkin",
            "frequency_hz": 32_000,
            "rtc_mode": True,
            "timestamp_scale_numerator": 125,
            "timestamp_scale_denominator": 4,
            "board_default": bool(default),
            "qualification": "PRODUCTION",
        }
    return {
        "source": "internal_auto_pll_rc",
        "frequency_hz": None,
        "rtc_mode": False,
        "timestamp_scale_numerator": 32,
        "timestamp_scale_denominator": 30,
        "board_default": not bool(default),
        "qualification": "PROVISIONAL_REGISTER_READBACK_REQUIRED",
    }


def imu_pin9_configuration(
    board_profile: str,
    sensor_clkin_32000hz: int,
    int2_fifo_full: int,
) -> dict[str, object]:
    if sensor_clkin_32000hz not in (0, 1):
        raise ValueError("sensor CLKIN selection must be 0 or 1")
    if int2_fifo_full not in (0, 1):
        raise ValueError("INT2 FIFO-full selection must be 0 or 1")
    route = BOARD_IMU_PIN9_ROUTES.get(board_profile)
    if route is None:
        raise ValueError("IMU pin-9 selection names an unsupported board")
    if sensor_clkin_32000hz and int2_fifo_full:
        raise ValueError("sensor CLKIN and INT2 both claim IMU pin 9")
    if sensor_clkin_32000hz and not route["supports_sensor_clkin_32000hz"]:
        raise ValueError("selected board does not route 32 kHz sensor CLKIN")
    if int2_fifo_full and not route["supports_int2_fifo_full"]:
        raise ValueError("selected board does not route IMU INT2")

    if sensor_clkin_32000hz:
        function = "sensor_clkin_32000hz"
        qualification = "PRODUCTION"
    elif int2_fifo_full:
        function = "int2_latched_fifo_full"
        qualification = "DEFERRED_HW_REGISTER_READBACK_AND_IRQ_STIMULUS"
    elif route["board_routed"]:
        function = "unused_high_impedance"
        qualification = "DEFERRED_HW_PIN_STATE_READBACK"
    else:
        function = "not_connected"
        qualification = "BOARD_NOT_ROUTED"

    return {
        "sensor_pin": 9,
        "board_routed": route["board_routed"],
        "mcu_gpio": route["mcu_gpio"],
        "exti_line": route["exti_line"],
        "timer_output": route["timer_output"],
        "function": function,
        "sensor_clkin_32000hz": bool(sensor_clkin_32000hz),
        "int2_fifo_full": bool(int2_fifo_full),
        "qualification": qualification,
    }


def build_document(args: argparse.Namespace) -> dict[str, object]:
    characterize_gyro_ringdown_guard = int(
        args.characterize_gyro_ringdown_guard
    )
    requested_dwell_us = int(
        args.gyro_ringdown_guard_requested_dwell_us
    )
    expected_dwell_us = (
        GYRO_RINGDOWN_GUARD_DWELL_US
        if characterize_gyro_ringdown_guard == 1
        else 0
    )
    if characterize_gyro_ringdown_guard not in (0, 1):
        raise ValueError("characterize gyro ring-down guard must be 0 or 1")
    if requested_dwell_us != expected_dwell_us:
        raise ValueError(
            "gyro ring-down guard requested dwell must be "
            f"{expected_dwell_us} us when the guard is "
            f"{characterize_gyro_ringdown_guard}"
        )
    if (
        int(args.imu_debug_stream) == 1
        and re.fullmatch(r"[0-9a-f]{64}", args.source_tree_sha256) is None
    ):
        raise ValueError(
            "IMUDBG builds require a lowercase 64-digit source-tree SHA-256"
        )
    sources = token_list(args.sources)
    definitions = token_list(args.definitions)
    includes = token_list(args.includes)
    imu_trigger_mode = effective_integer_definition(
        definitions,
        argument=args.imu_trigger_mode,
        macro="ICM_IMU_TRIGGER_MODE",
        allowed=(1, 2),
    )
    dxl_latency_test_no_imu = effective_integer_definition(
        definitions,
        argument=args.dxl_latency_test_no_imu,
        macro="ICM_DXL_LATENCY_TEST_NO_IMU",
        allowed=(0, 1),
    )
    dxl_latency_diagnostics = effective_integer_definition(
        definitions,
        argument=args.dxl_latency_diagnostics,
        macro="ICM_DXL_LATENCY_DIAGNOSTICS",
        allowed=(0, 1),
    )
    dxl_crc_strict_hw = effective_integer_definition(
        definitions,
        argument=args.dxl_crc_strict_hw,
        macro="DXL_CRC_STM32_STRICT_HW",
        allowed=(0, 1),
    )
    stm32_cordic_math = effective_integer_definition(
        definitions,
        argument=args.stm32_cordic_math,
        macro="STM32C5_CORDIC_MATH",
        allowed=(0, 1),
    )
    stm32c5_cordic_hil = effective_integer_definition(
        definitions,
        argument=args.stm32c5_cordic_hil,
        macro="STM32C5_CORDIC_HIL",
        allowed=(0, 1),
    )
    mount_alignment_workflow = effective_integer_definition(
        definitions,
        argument=args.mount_alignment_workflow,
        macro="ICM_MOUNT_ALIGNMENT_WORKFLOW",
        allowed=(0, 1),
    )
    mount_alignment_ab_bypass = effective_integer_definition(
        definitions,
        argument=args.mount_alignment_ab_bypass,
        macro="ICM_MOUNT_ALIGNMENT_AB_BYPASS",
        allowed=(0, 1),
    )
    if (
        mount_alignment_ab_bypass == 1
        and mount_alignment_workflow != 0
    ):
        raise ValueError(
            "ICM_MOUNT_ALIGNMENT_AB_BYPASS=1 requires "
            "ICM_MOUNT_ALIGNMENT_WORKFLOW=0"
        )
    specialized_role = (
        int(args.handoff_diagnostics) == 1
        or int(args.imu_debug_stream) == 1
    )
    if specialized_role and mount_alignment_workflow != 0:
        raise ValueError(
            "handoff and IMUDBG roles require "
            "ICM_MOUNT_ALIGNMENT_WORKFLOW=0"
        )
    if (
        not specialized_role
        and mount_alignment_workflow != 1
        and mount_alignment_ab_bypass != 1
    ):
        raise ValueError(
            "ordinary IMU roles require "
            "ICM_MOUNT_ALIGNMENT_WORKFLOW=1"
        )
    if (
        args.profile == "production_1k"
        and mount_alignment_workflow != 1
        and mount_alignment_ab_bypass != 1
    ):
        raise ValueError(
            "production_1k requires ICM_MOUNT_ALIGNMENT_WORKFLOW=1"
        )
    if (
        int(args.imu_debug_stream) == 1
        and stm32_cordic_math != 0
    ):
        raise ValueError(
            "IMUDBG raw-characterization builds require "
            "STM32C5_CORDIC_MATH=0 because the production estimator is absent"
        )
    if stm32c5_cordic_hil == 1 and stm32_cordic_math != 1:
        raise ValueError(
            "STM32C5_CORDIC_HIL requires STM32C5_CORDIC_MATH"
        )
    artifact_role, flashable = artifact_role_for_build(
        int(args.lto),
        variant=args.variant,
        has_production_estimator=int(args.imu_debug_stream) == 0,
        stm32_cordic_math=stm32_cordic_math,
        stm32c5_cordic_hil=stm32c5_cordic_hil,
    )
    if args.profile == "production_1k" and dxl_crc_strict_hw != 1:
        raise ValueError(
            "production_1k requires the strict STM32 hardware CRC policy"
        )
    fixed_default_vqf_1khz = effective_integer_definition(
        definitions,
        argument=args.fixed_default_vqf_1khz,
        macro="IMU_PIPELINE_USE_FIXED_DEFAULT_VQF_1KHZ",
        allowed=(0, 1),
    )
    int2_fifo_full = effective_integer_definition(
        definitions,
        argument=args.int2_fifo_full,
        macro="ICM42688_ENABLE_INT2_FIFO_FULL",
        allowed=(0, 1),
    )
    frame = frame_document(args)
    sensor_clock = sensor_clock_document(args, definitions)
    imu_pin9 = imu_pin9_configuration(
        args.board_profile,
        int(args.sensor_clkin_32000hz),
        int2_fifo_full,
    )
    effective_cflags = normalize_generated_output_paths(
        args.cflags,
        output=args.output,
        header_output=args.header_output,
    )
    effective_ldflags = normalize_generated_output_paths(
        args.ldflags,
        output=args.output,
        header_output=args.header_output,
    )
    payload: dict[str, object] = {
        "schema": 1,
        "profile": args.profile,
        "frame": frame,
        "sensor_clock": sensor_clock,
        "imu_pin9": imu_pin9,
        "lto": int(args.lto),
        "variant": args.variant,
        "artifact_role": artifact_role,
        "flashable": flashable,
        "qualification_markings": [artifact_role],
        "debug": int(args.debug),
        "features": {
            "warnings_as_errors": int(args.warnings_as_errors),
            "handoff_diagnostics": int(args.handoff_diagnostics),
            "legacy_debug_diagnostics": int(args.legacy_debug_diagnostics),
            "imu_debug_stream": int(args.imu_debug_stream),
            "imu_trigger_mode": imu_trigger_mode,
            "dxl_latency_test_no_imu": dxl_latency_test_no_imu,
            "dxl_latency_diagnostics": dxl_latency_diagnostics,
            "dxl_crc_strict_hw": dxl_crc_strict_hw,
            "stm32_cordic_math": stm32_cordic_math,
            "stm32c5_cordic_hil": stm32c5_cordic_hil,
            "mount_alignment_workflow": mount_alignment_workflow,
            "mount_alignment_ab_bypass": mount_alignment_ab_bypass,
            "fixed_default_vqf_1khz": fixed_default_vqf_1khz,
            "int2_fifo_full": int2_fifo_full,
            "post_self_test_soft_reset": int(
                args.post_self_test_soft_reset
            ),
            "characterize_gyro_ringdown_guard": (
                characterize_gyro_ringdown_guard
            ),
            "gyro_ringdown_guard_requested_dwell_us": requested_dwell_us,
        },
        "provenance": {
            "git_revision": args.git_revision,
            "git_dirty": int(args.git_dirty),
            "source_tree_sha256": args.source_tree_sha256,
        },
        "compiler": compiler_identity(args.compiler),
        "tools": {
            "objcopy_command": args.objcopy,
            "size_command": args.size_tool,
        },
        "sources": sources,
        "source_list_sha256": sha256_bytes(
            canonical_payload_bytes({"sources": sources})
        ),
        "definitions": definitions,
        "includes": includes,
        "effective_cflags": effective_cflags,
        "effective_cflags_sha256": sha256_bytes(
            effective_cflags.encode("utf-8")
        ),
        "effective_ldflags": effective_ldflags,
        "effective_ldflags_sha256": sha256_bytes(
            effective_ldflags.encode("utf-8")
        ),
        "linker_script": args.linker_script,
    }
    document = dict(payload)
    document["effective_build_config_sha256"] = sha256_bytes(
        canonical_payload_bytes(payload)
    )
    return document


def verify_document(document: dict[str, object]) -> bool:
    stored = document.get("effective_build_config_sha256")
    if not isinstance(stored, str) or len(stored) != 64:
        return False
    payload = dict(document)
    del payload["effective_build_config_sha256"]
    return stored == sha256_bytes(canonical_payload_bytes(payload))


def write_if_changed(path: pathlib.Path, document: dict[str, object]) -> None:
    rendered = (
        json.dumps(document, indent=2, sort_keys=True, ensure_ascii=True) + "\n"
    ).encode("utf-8")
    if path.is_file() and path.read_bytes() == rendered:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f".{path.name}.tmp")
    temporary.write_bytes(rendered)
    temporary.replace(path)


def generated_header(document: dict[str, object]) -> bytes:
    digest = document.get("effective_build_config_sha256")
    artifact_role = document.get("artifact_role")
    flashable = document.get("flashable")
    if (
        not isinstance(digest, str)
        or re.fullmatch(r"[0-9a-f]{64}", digest) is None
        or artifact_role
        not in (
            *VARIANT_ROLES.values(),
            ANALYSIS_ARTIFACT_ROLE,
            CORDIC_HIL_ARTIFACT_ROLE,
        )
        or type(flashable) is not bool
        or (artifact_role in VARIANT_ROLES.values()) is not flashable
        or not artifact_policy_matches_document(document)
        or not verify_document(document)
    ):
        raise ValueError("cannot generate a header from an invalid build document")
    return (
        "/* Generated by build_config_manifest.py; do not edit. */\n"
        "#ifndef ICM_EFFECTIVE_BUILD_CONFIG_GENERATED_H\n"
        "#define ICM_EFFECTIVE_BUILD_CONFIG_GENERATED_H\n"
        f'#define ICM_EFFECTIVE_BUILD_CONFIG_SHA256 "{digest}"\n'
        f'#define ICM_BUILD_ARTIFACT_ROLE "{artifact_role}"\n'
        f"#define ICM_BUILD_INSTRUMENTED {int(bool(document['variant']))}u\n"
        f"#define ICM_BUILD_ARTIFACT_FLASHABLE {int(flashable)}u\n"
        "#endif\n"
    ).encode("ascii")


def write_header_if_changed(
    path: pathlib.Path, document: dict[str, object]
) -> None:
    rendered = generated_header(document)
    if path.is_file() and path.read_bytes() == rendered:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f".{path.name}.tmp")
    temporary.write_bytes(rendered)
    temporary.replace(path)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=pathlib.Path, required=True)
    parser.add_argument("--header-output", type=pathlib.Path, required=True)
    parser.add_argument("--profile", required=True)
    parser.add_argument("--board-profile", required=True)
    parser.add_argument("--frame-transform-id", required=True)
    parser.add_argument("--frame-transform-name", required=True)
    parser.add_argument("--sensor-to-body-matrix", required=True)
    parser.add_argument("--frame-qualification", required=True)
    parser.add_argument("--variant", choices=VARIANT_ROLES, required=True)
    parser.add_argument("--lto", choices=("0", "1"), required=True)
    parser.add_argument("--debug", choices=("0", "1"), required=True)
    parser.add_argument("--warnings-as-errors", choices=("0", "1"), required=True)
    parser.add_argument("--handoff-diagnostics", choices=("0", "1"), required=True)
    parser.add_argument(
        "--mount-alignment-workflow", choices=("0", "1"), required=True
    )
    parser.add_argument(
        "--mount-alignment-ab-bypass", choices=("0", "1"), required=True
    )
    parser.add_argument(
        "--legacy-debug-diagnostics", choices=("0", "1"), required=True
    )
    parser.add_argument("--imu-debug-stream", choices=("0", "1"), required=True)
    parser.add_argument("--imu-trigger-mode", choices=("1", "2"), required=True)
    parser.add_argument(
        "--dxl-latency-test-no-imu", choices=("0", "1"), required=True
    )
    parser.add_argument(
        "--dxl-latency-diagnostics", choices=("0", "1"), required=True
    )
    parser.add_argument(
        "--dxl-crc-strict-hw", choices=("0", "1"), required=True
    )
    parser.add_argument(
        "--stm32-cordic-math", choices=("0", "1"), required=True
    )
    parser.add_argument(
        "--stm32c5-cordic-hil", choices=("0", "1"), required=True
    )
    parser.add_argument(
        "--fixed-default-vqf-1khz", choices=("0", "1"), required=True
    )
    parser.add_argument(
        "--sensor-clkin-32000hz", choices=("0", "1"), required=True
    )
    parser.add_argument(
        "--int2-fifo-full", choices=("0", "1"), required=True
    )
    parser.add_argument(
        "--post-self-test-soft-reset", choices=("0", "1"), required=True
    )
    parser.add_argument(
        "--characterize-gyro-ringdown-guard",
        choices=("0", "1"),
        required=True,
    )
    parser.add_argument(
        "--gyro-ringdown-guard-requested-dwell-us",
        choices=("0", str(GYRO_RINGDOWN_GUARD_DWELL_US)),
        required=True,
    )
    parser.add_argument("--git-revision", required=True)
    parser.add_argument("--git-dirty", choices=("0", "1"), required=True)
    parser.add_argument("--source-tree-sha256", required=True)
    parser.add_argument("--compiler", required=True)
    parser.add_argument("--objcopy", required=True)
    parser.add_argument("--size-tool", required=True)
    parser.add_argument("--sources", required=True)
    parser.add_argument("--definitions", required=True)
    parser.add_argument("--includes", required=True)
    parser.add_argument("--cflags", required=True)
    parser.add_argument("--ldflags", required=True)
    parser.add_argument("--linker-script", required=True)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    document = build_document(args)
    if not verify_document(document):
        raise RuntimeError("internal build configuration digest failure")
    write_if_changed(args.output, document)
    write_header_if_changed(args.header_output, document)
    print(document["effective_build_config_sha256"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
