"""Execute a notebook top to bottom (fresh kernel) in its own folder and save the outputs in place."""
import sys
import time
from pathlib import Path

import nbformat
from nbclient import NotebookClient
from nbclient.exceptions import CellExecutionError

path = Path(sys.argv[1]).resolve()
nb = nbformat.read(path, as_version=4)
client = NotebookClient(nb, timeout=1200, kernel_name="python3", resources={"metadata": {"path": str(path.parent)}})
t0 = time.time()
try:
    client.execute()
    status = 0
except CellExecutionError as e:
    print("CELL ERROR:\n", str(e)[:4000])
    status = 1
nbformat.write(nb, path)
n_err = sum(1 for c in nb.cells if c.cell_type == "code" for o in c.get("outputs", []) if o.get("output_type") == "error")
n_code = sum(1 for c in nb.cells if c.cell_type == "code")
n_exec = sum(1 for c in nb.cells if c.cell_type == "code" and c.get("execution_count"))
print(f"executed {n_exec}/{n_code} code cells in {time.time() - t0:.1f}s | cells with errors: {n_err}")
sys.exit(status)
