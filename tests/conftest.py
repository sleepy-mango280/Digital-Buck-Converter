import os

import pytest

from buck import spice


@pytest.fixture(scope="session", autouse=True)
def separate_simulation_folder():
    # Parallel test workers and the result scripts must not overwrite each other.
    worker = os.environ.get("PYTEST_XDIST_WORKER", "main")
    spice.RUN_DIR = spice.RUN_DIR.parent / "spice-tests" / worker
