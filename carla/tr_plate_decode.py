#!/usr/bin/env python3
"""Turkish-format constrained decoding for fast-plate-ocr.

fast-plate-ocr's CCT models output, for each of 10 character slots, a probability over 37 symbols
(0-9, A-Z, pad '_'). FastALPR keeps only the top symbol per slot, so a blurred '3' that the model
thinks is 45% '1' / 40% '3' comes out as '1' even when the slot must be a province digit.

Here we keep the whole 10 x 37 table and pick the most probable string that is a valid Turkish
plate instead:
    province 01..81  +  letters  +  digits, padded with '_' to 10 slots
    (1 letter, 4 digits) | (2 letters, 3-4 digits) | (3 letters, 2-3 digits)
letters from the 23 used on Turkish plates (no Q, W, X, no C-cedilla, G-breve, ...).
Score = sum of log-probabilities over all 10 slots, i.e. the format-constrained maximum
a-posteriori reading. Several frames of the same car can be fused by adding their log tables.

    from tr_plate_decode import TurkishPlateReader
    reader = TurkishPlateReader()                 # wraps FastALPR's detector + OCR model
    for r in reader.read(frame_bgr):
        print(r["free"], r["turkish"], r["p_turkish"], r["region"])
"""
import math

import cv2
import numpy as np

TR_LETTERS = "ABCDEFGHIJKLMNOPRSTUVYZ"
TEMPLATES = [(1, 4), (2, 3), (2, 4), (3, 2), (3, 3)]        # (letters, digits)
PROVINCES = [f"{i:02d}" for i in range(1, 82)]


class TurkishDecoder:
    def __init__(self, alphabet, slots, pad="_"):
        self.alphabet, self.slots, self.pad = alphabet, slots, pad
        idx = {ch: i for i, ch in enumerate(alphabet)}
        self.i_pad = idx[pad]
        self.i_digits = np.array([idx[c] for c in "0123456789"])
        self.i_letters = np.array([idx[c] for c in TR_LETTERS])
        self.prov = np.array([[idx[p[0]], idx[p[1]]] for p in PROVINCES])

    def decode(self, logp):
        """logp: (slots, len(alphabet)) log-probabilities. Returns (plate, log-score)."""
        best = (None, -math.inf)
        prov_scores = logp[0, self.prov[:, 0]] + logp[1, self.prov[:, 1]]
        pi = int(np.argmax(prov_scores))
        for n_let, n_dig in TEMPLATES:
            if 2 + n_let + n_dig > self.slots:
                continue
            score = prov_scores[pi]
            text = PROVINCES[pi]
            pos = 2
            for _ in range(n_let):
                j = int(np.argmax(logp[pos, self.i_letters]))
                score += logp[pos, self.i_letters[j]]
                text += TR_LETTERS[j]
                pos += 1
            for _ in range(n_dig):
                j = int(np.argmax(logp[pos, self.i_digits]))
                score += logp[pos, self.i_digits[j]]
                text += str(j)
                pos += 1
            score += logp[pos:, self.i_pad].sum()          # remaining slots must be padding
            if score > best[1]:
                best = (text, float(score))
        return best

    def free(self, logp):
        """Unconstrained argmax reading (what FastALPR prints)."""
        return "".join(self.alphabet[i] for i in logp.argmax(1)).rstrip(self.pad)


class TurkishPlateReader:
    def __init__(self, detector_model="yolo-v9-s-608-license-plate-end2end", ocr_model="cct-s-v2-global-model",
                 providers=("CUDAExecutionProvider", "CPUExecutionProvider")):
        from fast_alpr import ALPR
        self.alpr = ALPR(detector_model=detector_model, ocr_model=ocr_model,
                         detector_providers=list(providers), ocr_providers=list(providers))
        self.rec = self.alpr.ocr.ocr_model
        c = self.rec.config
        self.dec = TurkishDecoder(c.alphabet, c.max_plate_slots, c.pad_char)
        self.outputs = [o.name for o in self.rec.model.get_outputs()]
        self.regions = list(getattr(c, "plate_regions", None) or [])

    def plate_logprobs(self, crop_bgr):
        """(slots, alphabet) log-probabilities and the region guess for one plate crop."""
        from fast_plate_ocr.inference.plate_recognizer import _load_image_from_source, preprocess_image
        mode = self.rec.config.image_color_mode
        img = cv2.cvtColor(crop_bgr, cv2.COLOR_BGR2RGB if mode == "rgb" else cv2.COLOR_BGR2GRAY)
        x = preprocess_image(_load_image_from_source(img, self.rec.config))
        out = dict(zip(self.outputs, self.rec.model.run(self.outputs, {"input": x})))
        p = out["plate"].reshape(self.dec.slots, len(self.dec.alphabet))
        region = None
        if "region" in out and self.regions:
            r = out["region"].reshape(-1)
            region = (self.regions[int(r.argmax())], float(r.max()))
        return np.log(np.clip(p, 1e-9, 1.0)), region

    def read(self, frame_bgr, boxes=None):
        """Detect plates (or use given (x1,y1,x2,y2) boxes) and decode each one."""
        if boxes is None:
            boxes = [(d.bounding_box.x1, d.bounding_box.y1, d.bounding_box.x2, d.bounding_box.y2)
                     for d in self.alpr.detector.predict(frame_bgr)]
        results = []
        h, w = frame_bgr.shape[:2]
        for x1, y1, x2, y2 in boxes:
            crop = frame_bgr[max(0, y1):min(h, y2), max(0, x1):min(w, x2)]
            if crop.size == 0:
                continue
            logp, region = self.plate_logprobs(crop)
            plate, score = self.dec.decode(logp)
            results.append(dict(box=(x1, y1, x2, y2), logp=logp, free=self.dec.free(logp),
                                turkish=plate, p_turkish=math.exp(score), region=region))
        return results

    def fuse(self, logps):
        """Combine several frames of one car: add the log tables, then decode once."""
        return self.dec.decode(np.sum(logps, axis=0))
