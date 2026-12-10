# Copyright 2026 Niel MBEDE
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Logic of the page (web/js/model.js and demo.js), tested with Node.js when it is installed.

The page needs no Node.js; only these tests do. Without it they are skipped.
"""

from pathlib import Path
import shutil
import subprocess

import pytest

TESTS = sorted((Path(__file__).parent / 'web').glob('*.test.mjs'))


@pytest.mark.skipif(shutil.which('node') is None, reason='Node.js not installed')
def test_page_logic_with_node():
    result = subprocess.run(['node', '--test', *map(str, TESTS)], capture_output=True,
                            text=True, timeout=120)
    assert result.returncode == 0, result.stdout[-4000:] + result.stderr[-2000:]
