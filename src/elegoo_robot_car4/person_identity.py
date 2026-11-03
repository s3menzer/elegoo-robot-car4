# Copyright (c) Michele De Stefano - 2026.
"""Identification of detected people using reference images.

Ultralytics is used by the controller to detect people.  YOLO's ``person``
class does not identify individuals, so this module adds a small image
re-identification step.  A pretrained torchvision ResNet is used as an
embedding extractor and images in ``persons/<name>/`` are used as reference
images.
"""

from pathlib import Path

import cv2 as cv
import numpy as np
import torch
from PIL import Image
from torchvision.models import ResNet18_Weights, resnet18


IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png", ".bmp", ".webp"}


class PersonIdentityRecognizer:
    """Recognize people from reference images arranged in named folders."""

    def __init__(
        self,
        persons_dir: str | Path = "persons",
        threshold: float = 0.72,
    ) -> None:
        self.persons_dir = Path(persons_dir)
        self.threshold = threshold
        self._names: list[str] = []
        self._references: torch.Tensor | None = None
        self._device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        if self.persons_dir.is_dir():
            self._load_references()

    @property
    def enabled(self) -> bool:
        return self._references is not None and bool(self._names)

    def _load_references(self) -> None:
        """Load reference images and build one normalized embedding per name."""
        weights = ResNet18_Weights.DEFAULT
        self._transform = weights.transforms()
        self._model = resnet18(weights=weights)
        self._model.fc = torch.nn.Identity()
        self._model.to(self._device).eval()

        names: list[str] = []
        embeddings: list[torch.Tensor] = []
        for person_dir in sorted(self.persons_dir.iterdir()):
            if not person_dir.is_dir() or person_dir.name.startswith("."):
                continue
            person_embeddings = []
            for image_path in sorted(person_dir.iterdir()):
                if image_path.suffix.lower() not in IMAGE_SUFFIXES:
                    continue
                image = cv.imread(str(image_path))
                if image is None:
                    continue
                person_embeddings.append(self._embedding(self._identity_crop(image)))
            if person_embeddings:
                centroid = torch.stack(person_embeddings).mean(dim=0)
                centroid = torch.nn.functional.normalize(centroid, dim=0)
                names.append(person_dir.name)
                embeddings.append(centroid)

        if embeddings:
            self._names = names
            self._references = torch.stack(embeddings)
        else:
            self._names = []
            self._references = None

    def _identity_crop(self, image: np.ndarray) -> np.ndarray:
        """Return the detected person crop.

        The controller deliberately avoids another downloaded face model.
        ResNet therefore compares the complete person crop, which works best
        when the reference images show the person in similar circumstances.
        """
        return image

    @torch.inference_mode()
    def _embedding(self, image: np.ndarray) -> torch.Tensor:
        rgb = cv.cvtColor(image, cv.COLOR_BGR2RGB)
        tensor = self._transform(Image.fromarray(rgb)).unsqueeze(0)
        tensor = tensor.to(self._device)
        embedding = self._model(tensor).squeeze(0)
        return torch.nn.functional.normalize(embedding, dim=0).cpu()

    @torch.inference_mode()
    def identify(self, person_crop: np.ndarray) -> tuple[str, float]:
        """Return ``(name, similarity)`` or ``("Unknown", similarity)``."""
        if not self.enabled or person_crop.size == 0:
            return "Unknown", 0.0
        embedding = self._embedding(self._identity_crop(person_crop))
        scores = torch.mv(self._references, embedding)
        index = int(torch.argmax(scores))
        score = float(scores[index])
        return (
            self._names[index] if score >= self.threshold else "Unknown",
            score,
        )
