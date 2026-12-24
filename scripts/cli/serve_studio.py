"""serve_studio.py: Serve the local Studio at 127.0.0.1:8881/studio/ and real API at 127.0.0.1:8882.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import argparse
import json
import re
import shutil
import sys
import threading
from functools import partial
from http.server import SimpleHTTPRequestHandler
from pathlib import Path

from orbexa.common.layout import ProjectLayout
from orbexa.service.contracts import LIVE_SERVICE, LiveServiceSettings
from orbexa.service.http import LoopbackHTTPServer, make_server
from orbexa.service.session import LiveSimulationService

THEORY_DOCUMENTS = (
    ("Nonlinear mission formulation", "nonlinear-mission.md"),
    ("Sensed adaptive tube MPC", "sensed-tube.md"),
    ("Navigation and physical bounds", "nonlinear-navigation.md"),
    ("Safe fleet fallback", "fleet-fallback.md"),
    ("Finite contact and attachment", "finite-contact.md"),
    ("Envisat geometry", "envisat.md"),
)


class LocalStudio:
    """The Studio viewer and the live simulator API of one process, on loopback only."""

    def __init__(self, settings, viewer_root, *, ui_port, api_port):
        """Bind both ports and export the viewer.

        The UI port is bound before the API exists. A failed UI bind then leaves no
        hidden API service and does not replace the listener of another program.

        Inputs:
            settings: LiveServiceSettings of the simulator API.
            viewer_root: folder that holds one viewer folder per UI port.
            ui_port, api_port: loopback ports; zero requests an available port.
        Raises OSError for an occupied port and ValueError for a Studio template
        without its body entry. Everything that was already open is closed first.
        """
        self.settings = settings
        self.service = self.api_server = self.ui_thread = None
        self.ui_server = self._bind_viewer(viewer_root / "unpublished-studio", ui_port)
        try:
            self.ui_root = (
                viewer_root
                / f"{settings.output_dir.name}-studio-{self.ui_server.server_port}"
            )
            self.ui_server.RequestHandlerClass = partial(
                SimpleHTTPRequestHandler, directory=str(self.ui_root)
            )
            self.service = LiveSimulationService(settings)
            self.api_server = make_server(
                self.service, port=api_port, viewer_port=self.ui_server.server_port
            )
            self.theory_count = self._export_viewer()
        except BaseException:
            self.close()
            raise

    @staticmethod
    def _bind_viewer(root, port):
        """Reserve only loopback; an occupied port never displaces its owner."""
        # Bind first. The handler is not started until its owned export is ready.
        try:
            server = LoopbackHTTPServer(
                ("127.0.0.1", port),
                partial(SimpleHTTPRequestHandler, directory=str(root)),
            )
        except OSError as error:
            raise OSError(
                f"Cannot start local Studio on 127.0.0.1:{port}: {error}; an existing server was not replaced"
            ) from error
        server.daemon_threads = True
        return server

    def _export_viewer(self):
        """Export an empty live catalog that names this API, and the theory guides.

        Outputs:
            Number of exported theory guides.
        """
        from orbexa.figures.publishing.studio import MissionStudio

        docs = self.settings.config_path.parent.parent / "docs"
        documents = {
            title: docs / name
            for title, name in THEORY_DOCUMENTS
            if (docs / name).is_file()
        }
        index = MissionStudio(self.ui_root).export(
            [], live=True, theory_documents=documents
        )
        self._localize_figures((docs / "figures").resolve())
        (self.ui_root / "index.html").write_text(
            '<!doctype html><html lang="en"><meta charset="utf-8">'
            '<meta http-equiv="refresh" content="0;url=studio/">'
            '<title>ORBEX-A Studio</title><a href="studio/">Open Mission Studio</a></html>',
            encoding="utf-8",
        )
        self._name_api(Path(index))
        return len(documents)

    def _localize_figures(self, folder):
        """Point the exported guides at local copies of their figures in ``folder``.

        The Markdown sources link to published generated figures. A local copy, when
        there is one, keeps the export independent of the hosted release.
        """
        public = "https://orbex-a.aaronjs.me/theory/figures/"
        for document in (self.ui_root / "studio").glob("theory-*.html"):
            text = document.read_text(encoding="utf-8")
            for name in set(
                re.findall(
                    re.escape(public) + r"([A-Za-z0-9_.-]+\.(?:svg|png|json|jpg|webp))",
                    text,
                )
            ):
                source = (folder / name).resolve()
                if source.is_file() and source.is_relative_to(folder):
                    destination = self.ui_root / "theory" / "figures" / name
                    destination.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copyfile(source, destination)
                    text = text.replace(public + name, "../theory/figures/" + name)
            document.write_text(text, encoding="utf-8")

    def _name_api(self, index):
        """Write the address of the API into the body entry of the viewer page."""
        content = index.read_text(encoding="utf-8")
        if "<body>" not in content:
            raise ValueError(
                "The current Studio template lacks its explicit body entry"
            )
        index.write_text(
            content.replace(
                "<body>",
                f'<body data-live-api-base="http://127.0.0.1:{self.api_server.server_port}">',
                1,
            ),
            encoding="utf-8",
        )

    def as_dict(self):
        """Return the addresses, output folders and update limit."""
        return {
            "service": LIVE_SERVICE,
            "url": f"http://127.0.0.1:{self.api_server.server_port}",
            "ui_url": f"http://127.0.0.1:{self.ui_server.server_port}/studio/",
            "ui_output_dir": str(self.ui_root),
            "theory_documents": self.theory_count,
            "output_dir": str(self.settings.output_dir),
            "maximum_updates": self.settings.maximum_updates,
        }

    def serve(self):
        """Serve the viewer in a thread, print one JSON line and serve the API."""
        self.ui_thread = threading.Thread(
            target=self.ui_server.serve_forever, name="orbexa-local-studio", daemon=True
        )
        self.ui_thread.start()
        print(json.dumps(self.as_dict()), flush=True)
        self.api_server.serve_forever(poll_interval=0.25)

    def close(self):
        """Close the live service and both servers."""
        if self.service is not None:
            self.service.close()
        if self.api_server is not None:
            self.api_server.server_close()
        if self.ui_thread is not None:
            self.ui_server.shutdown()
            self.ui_thread.join(3)
        self.ui_server.server_close()


class ServeStudioCommand:
    """Command line of the local Studio."""

    def __call__(self, argv=None):
        """Serve the local Studio viewer and the live simulator API.

        Inputs:
            argv: argument list, or None for sys.argv.
        Outputs:
            Exports the viewer under results/studio, prints one JSON line with the URLs
            and paths, then serves until interrupted and returns 0. Exits through
            parser.error on OSError, ValueError, TypeError or ImportError (including
            equal UI and API ports).
        """
        parser = self._parser()
        args = parser.parse_args(argv)
        studio = None
        try:
            studio = self._open(args)
            studio.serve()
        except KeyboardInterrupt:
            pass
        except (OSError, ValueError, TypeError, ImportError) as error:
            parser.error(str(error))
        finally:
            if studio is not None:
                studio.close()
        return 0

    @staticmethod
    def _parser():
        """Return the parser of the options."""
        parser = argparse.ArgumentParser(
            description="Serve the local Studio at 127.0.0.1:8881/studio/ and real API at 127.0.0.1:8882."
        )
        parser.add_argument(
            "--config", type=Path, required=True, help="Explicit Envisat scenario YAML"
        )
        parser.add_argument(
            "--spacecraft",
            type=Path,
            required=True,
            help="Explicit complete component geometry JSON",
        )
        parser.add_argument(
            "--output-dir",
            type=Path,
            help="Retained jobs; defaults to data/live-jobs. Viewers go to results/studio, one per UI port",
        )
        parser.add_argument(
            "--max-updates",
            type=int,
            default=1200,
            help="Positive outer-update cap <=1200; a cap is not completion",
        )
        parser.add_argument(
            "--ui-port",
            type=int,
            default=8881,
            help="Loopback Studio port; use 8893 to coexist with an older running service",
        )
        parser.add_argument(
            "--api-port",
            type=int,
            default=8882,
            help="Loopback simulator API port; the hosted viewer also checks 8894",
        )
        parser.add_argument(
            "--proof-deps",
            type=Path,
            help="Optional explicit directory containing the python-flint dependency",
        )
        return parser

    @staticmethod
    def _open(args):
        """Check the options and open the Studio that they describe."""
        if (
            not 0 <= args.ui_port <= 65535
            or not 0 <= args.api_port <= 65535
            or args.ui_port == args.api_port
            and args.ui_port != 0
        ):
            raise ValueError(
                "Declare distinct UI/API loopback ports in [0,65535]; zero requests an available port"
            )
        if args.proof_deps is not None:
            dependency = args.proof_deps.expanduser().resolve()
            if not dependency.is_dir():
                raise ValueError("Missing explicit proof dependency directory")
            sys.path.insert(0, str(dependency))
        layout = ProjectLayout.current()
        return LocalStudio(
            LiveServiceSettings(
                output_dir=args.output_dir or layout.data_root / "live-jobs",
                config_path=args.config,
                spacecraft_path=args.spacecraft,
                maximum_updates=args.max_updates,
            ),
            layout.results_root / "studio",
            ui_port=args.ui_port,
            api_port=args.api_port,
        )


main = ServeStudioCommand()


if __name__ == "__main__":
    raise SystemExit(main())
