"""Conservative stage joins: no inferred request/response association."""
import unittest
from bridge_timing_summary import summarize, stats
from bridge_timing_trace import EVENTS


def row(sequence, time, event, value=63, ingress=1, position=0, channel=0):
    result = dict(sequence=sequence, since_arm_us=time, event=event, event_name=EVENTS[event],
                  channel=channel, value=value, ingress_attempt=ingress, rx_position=position)
    if event == 11:
        result["receive_result"] = value
    return result


class Summary(unittest.TestCase):
    def summary(self, rows):
        return summarize({"duration_ms": 1000, "stop_reason": 2}, rows)

    def test_local_stages_and_chunks(self):
        rows = [row(0, 0, 10), row(1, 5, 11), row(2, 7, 1), row(3, 10, 2),
                row(4, 100, 3), row(5, 110, 4), row(6, 200, 6, 14, position=14),
                row(7, 220, 7, 14, position=14)]
        report = self.summary(rows)
        timings = report["channels"]["0"]["timings"]
        self.assertEqual(timings["receive_call_observed"]["mean_us"], 5)
        self.assertEqual(timings["receive_end_to_dma_enabled"]["mean_us"], 5)
        self.assertEqual(timings["dma_enabled_to_usart_tc_observed"]["mean_us"], 100)
        self.assertEqual(timings["network_chunk_submit_to_completion_observed"]["mean_us"], 20)
        self.assertEqual(report["last_record_since_arm_us"], 220)
        self.assertNotIn("response_wait", str(timings))

    def test_receive_attempt_never_claims_response_identity(self):
        rows = [row(0, 1, 6, 14, ingress=1, position=14), row(1, 2, 10, ingress=2),
                row(2, 3, 7, 14, ingress=2, position=14)]
        timings = self.summary(rows)["channels"]["0"]["timings"]
        self.assertEqual(set(timings), {"network_chunk_submit_to_completion_observed"})

    def test_failed_receive_cannot_pair_with_uart(self):
        rows = [row(0, 0, 10), row(1, 1, 11, -1), row(2, 2, 2)]
        timings = self.summary(rows)["channels"]["0"]["timings"]
        self.assertNotIn("receive_end_to_dma_enabled", timings)

    def test_resets_and_partial_traces_remain_unmatched(self):
        rows = [row(0, 0, 2), row(1, 1, 12), row(2, 2, 4), row(3, 3, 6)]
        result = self.summary(rows)["channels"]["0"]
        self.assertFalse(result["timings"])
        self.assertEqual(len(result["unmatched"]), 3)

    def test_network_bytes_and_ports_do_not_cross(self):
        rows = [row(0, 0, 6, 14, position=14), row(1, 1, 7, 14, position=14, channel=1),
                row(2, 2, 7, 15, position=15)]
        report = self.summary(rows)
        self.assertFalse(report["channels"]["0"]["timings"])
        self.assertFalse(report["channels"]["1"]["timings"])

    def test_percentile_uses_raw_samples(self):
        self.assertAlmostEqual(stats([0, 10])["p99_us"], 9.9)
        self.assertEqual(stats([]), {"n": 0})


if __name__ == "__main__":
    unittest.main()
