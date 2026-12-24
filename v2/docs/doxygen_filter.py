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

"""Render inline version namespaces with the public spelling used by callers."""

from pathlib import Path
import re
import sys

# Doxygen otherwise drops the outer namespaces in C++23's nested inline syntax:
# hal::stm32f1::inline v2 has to be read as hal::stm32f1.
source = Path(sys.argv[1]).read_text()
sys.stdout.write(
    re.sub(r"\bnamespace\s+(hal(?:::\w+)*)::inline\s+v[0-9]+", r"namespace \1",
           source))
