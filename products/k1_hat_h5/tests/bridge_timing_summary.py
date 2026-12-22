#!/usr/bin/env python3
"""Offline software-stage timing; never infer a DXL transaction from ingress IDs."""
import argparse
import hashlib
import json
from pathlib import Path
import statistics


def stats(values):
    ordered = sorted(values)
    if not ordered:
        return {"n": 0}
    index = (len(ordered) - 1) * .99
    low = int(index)
    high = min(low + 1, len(ordered) - 1)
    return {"n": len(ordered), "mean_us": statistics.fmean(ordered),
            "p99_us": ordered[low] + (ordered[high] - ordered[low]) * (index - low),
            "max_us": ordered[-1], "std_us": statistics.pstdev(ordered)}


def summarize(header, records):
    channels = {}
    for channel in sorted({r["channel"] for r in records}):
        pending = {}
        samples = {}
        pairs = []
        unmatched = []
        events = {}
        def abandon(key, reason):
            old = pending.pop(key, None)
            if old is not None:
                unmatched.append({"start_sequence": old["sequence"], "reason": reason})
            return old
        def pair(metric, first, last):
            elapsed = last["since_arm_us"] - first["since_arm_us"]
            if elapsed < 0:
                raise ValueError("Nonmonotonic stage timestamps")
            samples.setdefault(metric, []).append(elapsed)
            pairs.append({"metric": metric, "start_sequence": first["sequence"],
                          "end_sequence": last["sequence"], "elapsed_us": elapsed})
        for row in (r for r in records if r["channel"] == channel):
            event = row["event"]
            events[row["event_name"]] = events.get(row["event_name"], 0) + 1
            if event in (12, 13):
                for key in list(pending):
                    abandon(key, "reset_or_fault_invalidates_pair")
                continue
            if event == 10:
                for key in ("receive", "received", "accepted"):
                    abandon(key, "next_receive_before_pair_completion")
                pending["receive"] = row
            elif event == 11:
                first = pending.pop("receive", None)
                if first is not None and first["ingress_attempt"] == row["ingress_attempt"]:
                    pair("receive_call_observed", first, row)
                    if row["receive_result"] > 0:
                        pending["received"] = row
                else:
                    unmatched.append({"end_sequence": row["sequence"], "reason": "receive_begin_missing"})
            elif event == 1:
                first = pending.get("received")
                if first is not None and first["ingress_attempt"] == row["ingress_attempt"] and first["receive_result"] == row["value"]:
                    pending["accepted"] = row
            elif event == 2:
                first = pending.pop("received", None)
                accepted = pending.pop("accepted", None)
                if first is not None and accepted is not None and first["ingress_attempt"] == row["ingress_attempt"] and first["receive_result"] == row["value"]:
                    pair("receive_end_to_dma_enabled", first, row)
                abandon("tx", "new_tx_without_previous_tc")
                abandon("dma_tc", "new_tx_without_previous_usart_tc")
                pending["tx"] = row
            elif event == 3:
                first = pending.get("tx")
                if first is not None and first["ingress_attempt"] == row["ingress_attempt"] and first["value"] == row["value"]:
                    pair("dma_enabled_to_dma_tc_observed", first, row)
                    pending["dma_tc"] = row
            elif event == 4:
                first = pending.pop("tx", None)
                dma = pending.pop("dma_tc", None)
                if first is not None and first["ingress_attempt"] == row["ingress_attempt"] and first["value"] == row["value"]:
                    pair("dma_enabled_to_usart_tc_observed", first, row)
                    if dma is not None:
                        pair("dma_tc_to_usart_tc_observed", dma, row)
                else:
                    unmatched.append({"end_sequence": row["sequence"], "reason": "uart_start_missing_or_changed"})
            elif event == 6:
                abandon("net", "new_network_chunk_without_completion")
                pending["net"] = row
            elif event in (7, 8):
                first = pending.pop("net", None)
                if first is not None and first["value"] == row["value"] and (event == 8 or first["rx_position"] == row["rx_position"]):
                    metric = "network_chunk_submit_to_completion_observed" if event == 7 else "network_chunk_submit_to_failure_observed"
                    pair(metric, first, row)
                else:
                    unmatched.append({"end_sequence": row["sequence"], "reason": "network_submit_missing_or_changed"})
        for key in list(pending):
            abandon(key, "capture_ended_with_partial_stage")
        channels[str(channel)] = {"events": events, "timings": {k: stats(v) for k, v in samples.items()},
                                  "pairs": pairs, "unmatched": unmatched}
    return {"scope": "Pairs of bounded software observations, not physical wire timing or complete DXL responses",
            "records": len(records), "requested_duration_ms": header["duration_ms"],
            "last_record_since_arm_us": records[-1]["since_arm_us"] if records else None,
            "stop_reason": header.get("stop_reason"), "channels": channels,
            "limits": ["A full buffer freezes early: requested duration is not the recording duration.",
                       "Ingress IDs describe receive attempts, not matched DXL transactions.",
                       "No USART-TC to RX-response latency is inferred across requests.",
                       "Network timings describe chunks and SENDOK observation, not host arrival.",
                       "DWT and Orin clocks are not synchronized; timings include instrumentation.",
                       "Percentiles use recorded complete pairs only; partial stages remain explicit."]}


def main():
    from bridge_timing_trace import decode_rows, parse_header
    import struct
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--input", required=True, type=Path)
    p.add_argument("--output", type=Path)
    a = p.parse_args()
    raw = a.input.read_bytes()
    capture = json.loads(raw)
    # Revalidate raw records instead of trusting a precomputed records list.
    from bridge_timing_trace import HEADER_NAMES
    header = parse_header(struct.pack("<20I", *(capture["header"][k] for k in HEADER_NAMES)))
    rows = decode_rows(header, bytes.fromhex(capture["raw_hex"]))
    result = summarize(header, rows)
    result["input_sha256"] = hashlib.sha256(raw).hexdigest()
    text = json.dumps(result, indent=2) + "\n"
    if a.output:
        a.output.write_text(text)
    else:
        print(text, end="")


if __name__ == "__main__":
    main()
