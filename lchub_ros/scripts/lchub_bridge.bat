@echo off
set PYTHONUNBUFFERED=1
if defined LCHUB_PYTHON_EXECUTABLE (
	"%LCHUB_PYTHON_EXECUTABLE%" -u -m lchub_ros_py.bridge_node %*
) else (
	python -u -m lchub_ros_py.bridge_node %*
)