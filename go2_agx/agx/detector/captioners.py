#!/usr/bin/env python3
"""Captioners for the GPU detector service (detector_service.py): a text description of an object's image, for the
semantic map (once per map object, never on the per-frame path). One interface for all:

    cap = make_captioner("none" | "florence")
    text = cap.caption(jpeg_bytes)       # None when there is no captioner

  none      no captions
  florence  Florence-2 (the model the Florence-2 service on 127.0.0.1:8740 already has loaded, task
            <MORE_DETAILED_CAPTION>: its most descriptive one); needs start_perception_agx.sh

Another captioner (a small VLM such as SmolVLM, Moondream2 or Qwen2.5-VL, for richer attributes or questions about the
object) would be one more class here; those need a newer transformers than the Florence-2 venv, so their own venv or
container behind an HTTP call like this one.
"""
import json
import urllib.request

FLORENCE_URL = "http://127.0.0.1:8740/caption"


class NoCaptioner:
    name = "none"

    def caption(self, jpeg):
        return None


class FlorenceCaptioner:
    name = "florence"

    def caption(self, jpeg):
        req = urllib.request.Request(FLORENCE_URL, data=jpeg, headers={"Content-Type": "image/jpeg"}, method="POST")
        return json.loads(urllib.request.urlopen(req, timeout=30).read())["caption"]


CAPTIONERS = {"none": NoCaptioner, "florence": FlorenceCaptioner}


def make_captioner(kind):
    if kind not in CAPTIONERS:
        raise ValueError("unknown captioner %r (choose from %s)" % (kind, ", ".join(CAPTIONERS)))
    return CAPTIONERS[kind]()
