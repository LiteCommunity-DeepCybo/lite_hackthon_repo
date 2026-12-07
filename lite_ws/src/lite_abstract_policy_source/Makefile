.PHONY: help test contract testkit new-test demo demo-remote clean

help:
	@echo "make test        - 跑全量测试（无硬件、无 GPU）"
	@echo "make contract    - 只跑契约套件（-m contract，实现必须通过）"
	@echo "make testkit     - 自检测试模板（模板生成出来必须绿）"
	@echo "make new-test    - 生成契约测试骨架 KIND=policy NAME=act"
	@echo "make demo        - 无硬件跑通策略 → 限幅 → 遥操接管"
	@echo "make demo-remote - 跨进程拆分演示（JSON 报文）"
	@echo "make clean       - 清理缓存"

test:
	python3 -m pytest

contract:
	python3 -m pytest -m contract

testkit:
	python3 -m pytest tests/test_testkit.py

new-test:
	@echo "用法：make new-test KIND=policy NAME=act"
	python3 testkit/scripts/new_conformance_test.py --kind $(KIND) --name $(NAME) --out tests/

demo:
	python3 examples/run_fake_loop.py

demo-remote:
	python3 examples/remote_split.py

clean:
	rm -rf .pytest_cache **/__pycache__ __pycache__ build dist *.egg-info
