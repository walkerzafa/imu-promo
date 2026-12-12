"""Download every model the evaluation needs (resumable, proxy-aware).

Run:  python download.py            # downloads whatever is missing
      python download.py --list     # only show release assets, download nothing

GitHub is reached through the local proxy (http://127.0.0.1:7897) via an explicit
ProxyHandler, and TLS is verified against the certifi CA bundle in ./libs (the
Windows certificate store was not reliably enumerated across processes here).
"""
import argparse
import json
import os
import ssl
import sys
import time
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
MODELS = os.path.join(HERE, "models")
os.makedirs(MODELS, exist_ok=True)

PROXY = "http://127.0.0.1:7897"
os.environ.setdefault("HTTPS_PROXY", PROXY)
os.environ.setdefault("HTTP_PROXY", PROXY)

# Explicit opener: never depends on ambient environment variables.
#
# The SSL context is built from the certifi CA bundle rather than the Windows
# certificate store. On this machine the per-process enumeration of the system
# store is unreliable (the same URL validated in one python process and failed
# with CERTIFICATE_VERIFY_FAILED in the next, 24 probes); certifi was 24/24.
sys.path.insert(0, os.path.join(HERE, "libs"))
import certifi  # noqa: E402

_CTX = ssl.create_default_context(cafile=certifi.where())
_HTTPS = urllib.request.HTTPSHandler(context=_CTX)
_OPENER_PROXY = urllib.request.build_opener(
    urllib.request.ProxyHandler({"http": PROXY, "https": PROXY}), _HTTPS
)
_OPENER_DIRECT = urllib.request.build_opener(urllib.request.ProxyHandler({}), _HTTPS)


def open_url(req, timeout=60, use_proxy=True):
    """urlopen through the explicit proxy opener (or direct when use_proxy=False)."""
    opener = _OPENER_PROXY if use_proxy else _OPENER_DIRECT
    return opener.open(req, timeout=timeout)

TTS_REL = "https://github.com/k2-fsa/sherpa-onnx/releases/download/tts-models/"
ASR_REL = "https://github.com/k2-fsa/sherpa-onnx/releases/download/asr-models/"
DNSMOS_URL = "https://github.com/microsoft/DNS-Challenge/raw/master/DNSMOS/DNSMOS/sig_bak_ovr.onnx"

# filename -> url
# NOTE: kitten-nano-v1_0-zh-en-100tokens-fp16.tar.bz2 does NOT exist. The tts-models
# release (646 assets, checked 2026-11-23 via the GitHub API) only ships
# kitten-nano-en-* / kitten-mini-en-* / kitten-micro-en-* — all English-only per
# https://k2-fsa.github.io/sherpa/onnx/tts/kitten.html. A HuggingFace lookup of
# csukuangfj/kitten-nano-v1_0-zh-en-100tokens-fp16 returned 401/404. Not downloadable.
WANTED = {
    "sherpa-onnx-paraformer-zh-small-2024-03-09.tar.bz2": ASR_REL + "sherpa-onnx-paraformer-zh-small-2024-03-09.tar.bz2",
    "sig_bak_ovr.onnx": DNSMOS_URL,
    "vits-zh-hf-fanchen-C.tar.bz2": TTS_REL + "vits-zh-hf-fanchen-C.tar.bz2",
    "kokoro-multi-lang-v1_1.tar.bz2": TTS_REL + "kokoro-multi-lang-v1_1.tar.bz2",
}


def fetch(url, dest, retries=8):
    """Stream `url` to `dest` with resume support."""
    part = dest + ".part"
    for attempt in range(1, retries + 1):
        have = os.path.getsize(part) if os.path.exists(part) else 0
        req = urllib.request.Request(url, headers={"User-Agent": "Mozilla/5.0"})
        if have:
            req.add_header("Range", f"bytes={have}-")
        try:
            with open_url(req, timeout=60) as r, open(part, "ab" if have else "wb") as f:
                total = r.getheader("Content-Length")
                total = int(total) + have if total else None
                t0 = time.time()
                done = have
                while True:
                    chunk = r.read(1 << 20)
                    if not chunk:
                        break
                    f.write(chunk)
                    done += len(chunk)
                    if total and (done - have) % (50 << 20) < (1 << 20):
                        rate = (done - have) / max(time.time() - t0, 1e-6) / 2**20
                        print(f"    {done/2**20:7.1f}/{total/2**20:7.1f} MB  {rate:5.1f} MB/s", flush=True)
            if total and done < total:
                raise IOError(f"short read {done}/{total}")
            os.replace(part, dest)
            return True
        except Exception as e:  # noqa: BLE001
            print(f"    attempt {attempt}: {e}", flush=True)
            if r_status_is_416(e):
                # already complete
                os.replace(part, dest)
                return True
            time.sleep(min(30, 3 * attempt))
    return False


def r_status_is_416(e):
    return hasattr(e, "code") and e.code == 416


def list_assets(keys=("kokoro-multi-lang-v1_1", "fanchen-C", "kitten-nano", "paraformer-zh-small")):
    api = "https://api.github.com/repos/k2-fsa/sherpa-onnx/releases/tags/"
    for tag in ("tts-models", "asr-models"):
        d = json.load(open_url(api + tag, timeout=60))
        print(f"== {tag}: {len(d['assets'])} assets")
        for a in d["assets"]:
            n = a["name"]
            if any(k.lower() in n.lower() for k in keys):
                print(f"   {n:70s} {a['size']/2**20:8.1f} MB")


def extract(archive):
    import tarfile
    name = os.path.basename(archive).replace(".tar.bz2", "")
    out = os.path.join(MODELS, name)
    if os.path.isdir(out) and os.listdir(out):
        return out
    os.makedirs(out, exist_ok=True)
    with tarfile.open(archive, "r:bz2") as t:
        t.extractall(out, filter="data")
        # flatten if the archive wraps everything in one folder
        entries = [e for e in os.listdir(out) if not e.startswith(".")]
        if len(entries) == 1 and os.path.isdir(os.path.join(out, entries[0])):
            inner = os.path.join(out, entries[0])
            for e in os.listdir(inner):
                os.replace(os.path.join(inner, e), os.path.join(out, e))
            os.rmdir(inner)
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--grep", default="", help="with --list: comma separated substrings to show")
    ap.add_argument("--only", default="", help="comma separated substrings of filenames")
    a = ap.parse_args()
    if a.list:
        keys = tuple(a.grep.split(",")) if a.grep else ("kokoro-multi-lang-v1_1", "fanchen-C", "kitten-nano", "paraformer-zh-small")
        list_assets(keys)
        sys.exit(0)
    for name, url in WANTED.items():
        if a.only and not any(s in name for s in a.only.split(",")):
            continue
        dest = os.path.join(MODELS, name)
        print(f"[get] {name}", flush=True)
        if not os.path.exists(dest) and not fetch(url, dest):
            print(f"  FAILED: {url}", flush=True)
            continue
        print(f"  ok {os.path.getsize(dest)/2**20:.1f} MB", flush=True)
        if name.endswith(".tar.bz2"):
            out = extract(dest)
            print(f"  extracted -> {out}", flush=True)
