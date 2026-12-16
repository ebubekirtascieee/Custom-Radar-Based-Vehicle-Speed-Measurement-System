"""FPGA spectrum packet (RESP_SPECTRUM, 0xCC 0x78) helpers, shared by hil_drive.py and hil_dashboard.py.

The board sends it after the 14-byte telemetry packet of a frame when the host sets bit 15 of the
header's RESERVED field (fpga/rtl/Spectrum_Tx.v):

    0..1  SYNC 0xCC 0x78 | 2..3 FRAME_ID | 4..5 NBINS | 6.. NBINS x uint16 | CRC-8/SMBUS over 2..end-1

Each bin is the FFT power P of that bin as a pseudo-log2 value (Mitchell approximation):
value = msb(P) * 256 + 8 bits below the msb, so log2(P) ~ value / 256 and dB = value * 3.0103 / 256.
"""
import numpy as np

SYNC_SPEC = b"\xCC\x78"
REQ_SPECTRUM = 0x8000            # RESERVED field bit that asks the FPGA for packet C
SPEC_HDR = 6
FS = 10_000                      # FPGA sample rate after the CIC
NFFT = 1024
DF = FS / NFFT                   # 9.77 Hz per bin
DB_PER_LSB = 10 * np.log10(2) / 256


def crc8(data):
    c = 0
    for x in data:
        c ^= x
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c


def spectrum_len(buf):
    """Total length of the spectrum packet at the start of buf, or None if the header is incomplete."""
    if len(buf) < SPEC_HDR:
        return None
    n = int.from_bytes(buf[4:6], "little")
    return SPEC_HDR + 2 * n + 1


def parse_spectrum_packet(raw):
    """-> (frame_id, uint16 array of NBINS log values) or None on a bad sync/CRC."""
    if raw[:2] != SYNC_SPEC or len(raw) != spectrum_len(raw) or crc8(raw[2:-1]) != raw[-1]:
        return None
    fid = int.from_bytes(raw[2:4], "little")
    return fid, np.frombuffer(bytes(raw[SPEC_HDR:-1]), "<u2").copy()


def encode_log2(p):
    """Same compression as Spectrum_Tx.v, for integer powers p (array)."""
    p = np.asarray(p, dtype=object)
    out = np.zeros(p.shape, np.uint16)
    for i, v in np.ndenumerate(p):
        v = int(v)
        if v > 0:
            m = v.bit_length() - 1
            out[i] = (m << 8) | (((v << (53 - m)) >> 45) & 0xFF)
    return out


def to_db(vals):
    return np.asarray(vals, float) * DB_PER_LSB


def model_spectrum(q, nbins=128):
    """PC stand-in for the board's bins when running without it: DC removal, Hann window, 1024-point
    FFT, |X|^2, same log compression. Shape matches the FPGA; the absolute level does not (the FPGA's
    FIR gain and FFT scaling are not modelled), so the dashboard labels it as a model."""
    x = q.astype(float) - q.mean()
    X = np.fft.rfft(x * np.hanning(len(x)), NFFT)[:nbins]
    p = np.round(np.abs(X) ** 2).astype(np.int64)
    return encode_log2(p)
