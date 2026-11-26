"""Check a rebuild of the v1.0 source against the published edition at 90 DPI."""

import hashlib
import sys
from pathlib import Path

import pypdfium2 as pdfium


def page_hashes(path):
    with pdfium.PdfDocument(path) as document:
        for page in document:
            try:
                bitmap = page.render(scale=90 / 72)
                try:
                    image = bitmap.to_pil().convert("RGB")
                    checksum = hashlib.sha256(
                        f"{image.width}x{image.height}\n".encode()
                    )
                    checksum.update(image.tobytes())
                    yield checksum.hexdigest()
                finally:
                    bitmap.close()
            finally:
                page.close()


if __name__ == "__main__":
    reference = Path(__file__).with_name("v1.0-pages.sha256").read_text().splitlines()
    actual = list(page_hashes(sys.argv[1]))
    if len(actual) != len(reference):
        sys.exit(f"v1.0 layout changed from {len(reference)} to {len(actual)} pages")
    changed = [str(n) for n, (a, b) in enumerate(zip(actual, reference), 1) if a != b]
    if changed:
        sys.exit("v1.0 page rendering differs on pages " + ", ".join(changed))
    print(f"All {len(actual)} pages match the published v1.0 edition at 90 DPI.")
