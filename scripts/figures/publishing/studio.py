"""studio.py: Export recorded missions as a local replay workspace.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import hashlib
import html
import json
import re
import shutil
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from orbexa.common.layout import PACKAGE_ROOT
from orbexa.common.serialization import file_digest, fingerprint
from orbexa.evidence.projections.studio import StudioDataset
from orbexa.evidence.records.results import ADTMPCMissionResult


@dataclass
class StudioEntry:
    """One saved result and optional existing media within the export root.

    ``completed_on`` is the day the mission was completed, as an ISO date; the page
    shows it as "Simulation recorded on".
    """

    key: str
    title: str
    result: Any
    data_href: str
    video_href: str | None = None
    evidence_href: str | None = None
    lifecycle_href: str | None = None
    completed_on: str | None = None
    figures: Sequence[Mapping[str, str]] = ()


class MissionStudio:
    """Static exporter; web assets are distributed with the Python package.

    Link paths are relative to ``output_dir/studio`` and must resolve inside
    ``output_dir``. This renderer never launches a server or runs a simulation.
    """

    def __init__(self, output_dir: Path):
        """Store the resolved export root."""
        self.output_dir = Path(output_dir).resolve()

    def _target(self, href):
        """Return the resolved path of a link, also before ``studio`` exists."""
        return (self.output_dir / "studio" / href).resolve()

    def _link(self, value):
        """Return a local relative media link after checking it names an existing file.

        Outputs:
            Returns None for None. Raises ValueError for an absolute, drive or
            backslash path, or one that does not resolve to a file inside
            ``output_dir`` relative to ``output_dir/studio``.
        """
        if value is None:
            return None
        if ":" in value or "\\" in value or value.startswith("/"):
            raise ValueError("Studio media links must be local relative paths")
        path = self._target(value)
        if not path.is_relative_to(self.output_dir) or not path.is_file():
            raise ValueError(
                f"Studio link must resolve to an existing file inside the output root: {value}"
            )
        return value

    def export(
        self,
        entries: Sequence[StudioEntry],
        *,
        theory_documents: Mapping[str, Path] | None = None,
        live: bool = False,
    ) -> Path:
        """Write the Studio workspace for the entries and return its index path.

        Projects each result, checks that every raw record equals its result and
        that any lifecycle record is bound to that approach, then copies the
        packaged web assets into ``output_dir/studio``.

        Inputs:
            entries: saved results with their links; keys are unique.
            theory_documents: optional title to Markdown file mapping, rendered to
                HTML pages (requires the optional mistune dependency).
            live: whether the catalog is marked live; allows an empty entries list.

        Outputs:
            Writes mission-<key>.json per entry, theory-<n>.html, catalog.json and
            the assets, then adds a cache-busting version to local script and style
            references. Raises TypeError if ``live`` is not a bool, ValueError for
            an empty or duplicate-key catalog, an invalid key, an invalid link, a
            raw record or lifecycle mismatch, and ImportError if mistune is missing.
        """
        if type(live) is not bool:
            raise TypeError("live must be a boolean")
        if (not entries and not live) or len({entry.key for entry in entries}) != len(
            entries
        ):
            raise ValueError("Studio requires a nonempty catalog with unique keys")
        if any(not re.fullmatch(r"[A-Za-z0-9_-]+", entry.key) for entry in entries):
            raise ValueError(
                "Studio entry keys may contain only letters, digits, underscores and hyphens"
            )
        # Resolve and project all inputs before changing the export directory.
        projected = [
            (
                entry,
                StudioDataset(entry.result).to_dict(),
                self._link(entry.data_href),
                self._link(entry.video_href),
                self._link(entry.evidence_href),
                self._link(entry.lifecycle_href),
            )
            for entry in entries
        ]
        figures = {
            entry.key: [
                {"title": str(figure["title"]), "href": self._link(figure["href"])}
                for figure in entry.figures
            ]
            for entry in entries
        }
        lifecycle_outcomes = {}
        for entry, dataset, raw, _, _, lifecycle in projected:
            payload = json.loads(self._target(raw).read_text(encoding="utf-8"))
            recorded = ADTMPCMissionResult.from_dict(
                payload.get("result", payload)
            ).to_dict()
            if json.dumps(recorded, sort_keys=True, allow_nan=False) != json.dumps(
                entry.result.to_dict(), sort_keys=True, allow_nan=False
            ):
                raise ValueError(
                    f"Studio raw record differs from the supplied result: {entry.key}"
                )
            if lifecycle is not None:
                physical = json.loads(
                    self._target(lifecycle).read_text(encoding="utf-8")
                )
                expected = fingerprint(recorded)
                if (
                    physical.get("schema") != "orbexa.lifecycle.studio.v1"
                    or physical.get("approach_canonical_sha256") != expected
                    or physical.get("synthetic") is not dataset["synthetic"]
                ):
                    raise ValueError(
                        f"Lifecycle replay is not bound to this approach: {entry.key}"
                    )
                contacts = physical.get("surface_contacts", {})
                if physical.get("attachment_success") and set(contacts) != {
                    track["id"] for track in dataset["tracks"]
                }:
                    raise ValueError(
                        f"Lifecycle attachment record does not cover this fleet: {entry.key}"
                    )
                lifecycle_outcomes[entry.key] = dict(
                    physical["outcome"],
                    stages=physical.get("stages"),
                    attached_chaser_count=len(contacts)
                    if physical.get("attachment_success")
                    else 0,
                )
        documents = [
            (title, Path(path)) for title, path in (theory_documents or {}).items()
        ]
        document_text = [path.read_text(encoding="utf-8") for _, path in documents]
        if documents:
            try:
                import mistune
            except ImportError as exc:
                raise ImportError(
                    "Theory rendering requires the optional 'studio' dependency: pip install orbexa[studio]"
                ) from exc
        document_links = {
            Path(path).resolve(): f"theory-{index + 1}.html"
            for index, (_, path) in enumerate(documents)
        }
        studio = self.output_dir / "studio"
        studio.mkdir(parents=True, exist_ok=True)
        assets = PACKAGE_ROOT / "figures" / "studio"
        shutil.copytree(assets, studio, dirs_exist_ok=True)
        local_assets = sorted(path for path in assets.iterdir() if path.is_file())
        asset_bytes = b"".join(
            path.name.encode() + b"\0" + path.read_bytes() for path in local_assets
        )
        document_bytes = b"".join(
            title.encode() + b"\0" + text.encode() + b"\0"
            for (title, _), text in zip(documents, document_text)
        )
        asset_version = hashlib.sha256(asset_bytes + document_bytes).hexdigest()[:16]
        document_links = {
            path: name + "?v=" + asset_version for path, name in document_links.items()
        }
        catalog = {
            "schema": "orbexa.mission.studio.catalog.v1",
            "asset_version": asset_version,
            "entries": [],
            "theory": [],
            "live": live,
        }
        for entry, dataset, raw, video, evidence, lifecycle in projected:
            filename = f"mission-{entry.key}.json"
            (studio / filename).write_text(
                json.dumps(dataset, allow_nan=False, separators=(",", ":")),
                encoding="utf-8",
            )
            catalog["entries"].append(
                {
                    "key": entry.key,
                    "title": entry.title,
                    "completed_on": entry.completed_on,
                    "dataset": filename,
                    "dataset_bytes": (studio / filename).stat().st_size,
                    "data_href": raw,
                    "video_href": video,
                    "evidence_href": evidence,
                    "lifecycle_href": lifecycle,
                    "lifecycle_bytes": None
                    if lifecycle is None
                    else self._target(lifecycle).stat().st_size,
                    "physical_outcome": lifecycle_outcomes.get(entry.key),
                    "figures": figures[entry.key],
                    "raw_sha256": file_digest(studio / raw),
                }
            )
        for index, (title, source) in enumerate(documents):
            heading_ids = {}

            class DocumentRenderer(mistune.HTMLRenderer):
                """Markdown renderer with unique heading anchors and link checks."""

                def heading(self, text, level, heading_ids=heading_ids, **attrs):
                    """Return an HTML heading with a unique slug id."""
                    plain = html.unescape(re.sub(r"<[^>]+>", "", text)).lower()
                    slug = (
                        re.sub(r"\s+", "-", re.sub(r"[^\w\s-]", "", plain)).strip("-")
                        or "section"
                    )
                    count = heading_ids.get(slug, 0)
                    heading_ids[slug] = count + 1
                    anchor = slug if count == 0 else f"{slug}-{count}"
                    return f'<h{level} id="{html.escape(anchor, quote=True)}">{text}</h{level}>\n'

                def link(self, text, url, title=None, source=source):
                    """Return a link, rewriting bundled Markdown and missing targets.

                    Links to ``.md`` files become the bundle's theory page, or a span if
                    not included. Other local links that are not existing files in
                    the bundle become a span. Links to other sites open in a new tab,
                    because most sites refuse to be shown inside the Studio.
                    """
                    relative, separator, fragment = url.partition("#")
                    if ":" not in relative and relative.endswith(".md"):
                        target = (Path(source).parent / relative).resolve()
                        if target not in document_links:
                            return (
                                '<span title="Document not included in this bundle">'
                                + text
                                + "</span>"
                            )
                        url = document_links[target] + (
                            "#" + fragment if separator else ""
                        )
                    elif (
                        relative
                        and ":" not in relative
                        and not relative.startswith("//")
                    ):
                        target = (studio / relative).resolve()
                        if (
                            not target.is_relative_to(studio.parent)
                            or not target.is_file()
                        ):
                            return (
                                '<span title="Source file not included in this bundle">'
                                + text
                                + "</span>"
                            )
                    link = super().link(text, url, title)
                    if re.match(r"https?://", url):
                        link = link.replace(
                            "<a ", '<a target="_blank" rel="noopener" ', 1
                        )
                    return link

            markdown = mistune.create_markdown(
                renderer=DocumentRenderer(escape=True), plugins=["table", "math", "url"]
            )
            body = markdown(document_text[index])
            name = f"theory-{index + 1}.html"
            document = '<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">'
            document += f'<title>{html.escape(title)} · ORBEX-A</title><link rel="stylesheet" href="studio.css"><link rel="stylesheet" href="vendor/katex/katex.min.css">'
            document += (
                '<body class="theory-document"><main class="prose">' + body + "</main>"
            )
            document += '<script defer src="vendor/katex/katex.min.js"></script><script defer src="vendor/katex/auto-render.min.js"></script><script defer src="theory.js"></script></body></html>'
            (studio / name).write_text(document, encoding="utf-8")
            catalog["theory"].append(
                {"title": title, "href": name + "?v=" + asset_version}
            )
        (studio / "catalog.json").write_text(
            json.dumps(catalog, indent=2, allow_nan=False), encoding="utf-8"
        )
        # A refreshed saved-data export must not retain an older cached renderer.
        # Vendor URLs and their pinned registry bytes remain unchanged.
        names = {path.name for path in local_assets}
        for path in [studio / name for name in names if name.endswith(".js")] + list(
            studio.glob("*.html")
        ):
            content = path.read_text(encoding="utf-8")
            if path.suffix == ".js":
                content = re.sub(
                    r"(\b(?:from|import)\s*(?:\(\s*)?['\"])(\./[^'\"?]+\.js)(['\"])",
                    lambda match: (
                        f"{match[1]}{match[2]}?v={asset_version}{match[3]}"
                        if match[2][2:] in names
                        else match[0]
                    ),
                    content,
                )
            else:
                content = re.sub(
                    r"(\b(?:src|href)=['\"])([^'\"/?]+\.(?:js|css))(['\"])",
                    lambda match: (
                        f"{match[1]}{match[2]}?v={asset_version}{match[3]}"
                        if match[2] in names
                        else match[0]
                    ),
                    content,
                )
            path.write_text(content, encoding="utf-8")
        return studio / "index.html"
