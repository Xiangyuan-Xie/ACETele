"""Detached RGB-D frames, metadata and stream health."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from types import MappingProxyType

import numpy as np


@dataclass(frozen=True)
class CameraSnapshot:
    """One coherent UI refresh detached from producer-owned buffers."""

    images: Mapping[str, np.ndarray] = field(default_factory=dict)
    metadata: Mapping[str, str] = field(default_factory=dict)
    health: Mapping[str, str] = field(default_factory=dict)
    metrics: Mapping[str, str] = field(default_factory=dict)

    def __post_init__(self) -> None:
        images = {}
        for name, value in self.images.items():
            image = np.asarray(value).copy()
            image.setflags(write=False)
            images[str(name)] = image
        object.__setattr__(self, "images", MappingProxyType(images))
        object.__setattr__(self, "metadata", MappingProxyType(dict(self.metadata)))
        object.__setattr__(self, "health", MappingProxyType(dict(self.health)))
        object.__setattr__(self, "metrics", MappingProxyType(dict(self.metrics)))
