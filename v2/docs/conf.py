# Copyright 2026 Khalil Estell and the libhal contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Use the shared theme with a separate v2 API reference and XML output."""

from pathlib import Path
import runpy

shared_docs = Path(__file__).resolve().parents[2] / "docs"
globals().update(runpy.run_path(str(shared_docs / "conf.py")))

html_static_path = [str(shared_docs / "_static")]
templates_path = [str(shared_docs / "_templates")]
html_favicon = str(shared_docs / "_static/favicon.ico")
html_logo = str(shared_docs / "_static/logo.png")

# Module interface files contain C++ declarations.
breathe_domain_by_extension = {"cppm": "cpp"}

extensions = ["breathe", "myst_parser", "sphinx.ext.intersphinx"]
# Names from libhal, such as base classes and error types, link to its docs.
# main always exists, while each alpha's docs are removed by the next alpha.
intersphinx_mapping = {
    "libhal": ("https://libhal.github.io/api/libhal/main/", None),
}
