"""Check DMA ownership across the C5 services, beyond isolated HAL mocks."""

from collections import defaultdict
from pathlib import Path
import re
import unittest


SOURCES = Path(__file__).resolve().parents[1] / "App" / "Src"
ALLOCATION = re.compile(
    r"(?:\.(?:tx_channel|rx_channel|dma)\s*=\s*|"
    r"#define\s+\w+_DMA_CHANNEL\s+)(?:LL_)?(LPDMA[12]_CH\d+)\b"
)


def allocations(sources):
    owners = defaultdict(list)
    for path, text in sources.items():
        # Preserve newlines for diagnostics while ignoring commented examples.
        text = re.sub(r"/\*.*?\*/|//[^\n]*", lambda m: "\n" * m[0].count("\n"),
                      text, flags=re.DOTALL)
        for match in ALLOCATION.finditer(text):
            line = text.count("\n", 0, match.start()) + 1
            owners[match[1]].append(f"{path}:{line}")
    return owners


class DmaOwnershipTest(unittest.TestCase):
    def setUp(self):
        self.sources = {str(path.relative_to(SOURCES)): path.read_text()
                        for path in SOURCES.rglob("*.c")}

    def test_each_dma_channel_has_one_runtime_owner(self):
        owners = allocations(self.sources)
        # DXL RX/TX, two remote RX paths, BMS TX and LED output must be covered.
        self.assertGreaterEqual(sum(map(len, owners.values())), 6)
        duplicates = {channel: sites for channel, sites in owners.items()
                      if len(sites) > 1}
        self.assertEqual(duplicates, {}, f"DMA channel conflict: {duplicates}")

    def test_detects_original_dxl_remote2_collision(self):
        path = "services/c5_dxl_boot_service.c"
        self.sources[path], replaced = re.subn(
            r"(\.tx_channel\s*=\s*)LPDMA2_CH\d+",
            r"\g<1>LPDMA2_CH0", self.sources[path])
        self.assertEqual(replaced, 1)
        self.assertEqual(len(allocations(self.sources)["LPDMA2_CH0"]), 2)

    def test_dxl_dma_irq_matches_channel(self):
        source = self.sources["services/c5_dxl_boot_service.c"]
        for direction in ("tx", "rx"):
            channel = re.search(rf"\.{direction}_channel\s*=\s*(LPDMA\d_CH\d+)", source)
            irq = re.search(rf"\.{direction}_irqn\s*=\s*(LPDMA\d_CH\d+)_IRQn", source)
            self.assertIsNotNone(channel)
            self.assertIsNotNone(irq)
            self.assertEqual(channel[1], irq[1])


if __name__ == "__main__":
    unittest.main()
