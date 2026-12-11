# Copyright (c) 2021-2024 by Phase Advanced Sensor Systems Corp.
MODULE      := xtalx
MODULE_VERS := 1.5.6
MODULE_DEPS :=
MODULES := \
	setup.cfg \
	setup.py \
	xtalx/*.py \
	xtalx/daemons/*.py \
	xtalx/macos/*.py \
	xtalx/p_sensor/*.py \
	xtalx/t_sensor/*.py \
	xtalx/z_sensor/*.py \
	xtalx/modbus_adapter/*.py \
	xtalx/spi_adapter/*.py \
	xtalx/usbcmd/*.py \
	xtalx/tools/config/*.py \
	xtalx/tools/csv/*.py \
	xtalx/tools/influxdb/*.py \
	xtalx/tools/iter/*.py \
	xtalx/tools/math/*.py \
	xtalx/tools/memory/*.py \
	xtalx/tools/modbus/*.py \
	xtalx/tools/modbus_adapter/*.py \
	xtalx/tools/p_sensor/*.py \
	xtalx/tools/p_sensor/xtalx_monitor_app/*.py \
	xtalx/tools/p_sensor/xtalx_monitor_app/resources/*.png \
	xtalx/tools/serial/*.py \
	xtalx/tools/simulation/*.py \
	xtalx/tools/spi_adapter/*.py \
	xtalx/tools/t_sensor/*.py \
	xtalx/tools/usb/*.py \
	xtalx/tools/z_sensor/*.py
PYTHON := python3

# Each app's README.md, rendered as resources/README.pdf for the package.
# scripts/md2pdf.py needs markdown-it-py and PySide6's QtWebEngine, which
# only the machine building the package needs.
DOCS := \
	xtalx/tools/p_sensor/xtalx_monitor_app/resources/README.pdf

FLAKE_MODULES := xtalx tests
LINT_MODULES  := xtalx tests
WHEEL_PATH    := dist/$(MODULE)-$(MODULE_VERS)-py3-none-any.whl
TGZ_PATH      := dist/$(MODULE)-$(MODULE_VERS).tar.gz

.PHONY: all
all: test packages

.PHONY: clean
clean:
	rm -rf dist $(MODULE).egg-info build $(DOCS)
	find . -name "*.pyc" | xargs rm 2>/dev/null || true
	find . -name __pycache__ | xargs rm -r 2>/dev/null || true

.PHONY: test
test: flake8 lint unittest

.PHONY: flake8
flake8:
	$(PYTHON) -m flake8 $(FLAKE_MODULES)

.PHONY: lint
lint:
	pylint -j2 $(LINT_MODULES)

.PHONY: unittest
unittest:
	$(PYTHON) -m unittest discover -s tests -t .

.PHONY: install
install: $(WHEEL_PATH) | uninstall
	$(PYTHON) -m pip install $(WHEEL_PATH)

.PHONY: uninstall
uninstall:
	$(PYTHON) -m pip uninstall -y $(MODULE)

.PHONY: packages
packages: $(WHEEL_PATH)

.PHONY: publish
publish: all
	$(PYTHON) -m twine upload $(WHEEL_PATH) $(TGZ_PATH)

.PHONY: docs
docs: $(DOCS)

%/resources/README.pdf: %/README.md scripts/md2pdf.py
	$(PYTHON) scripts/md2pdf.py $< $@

$(WHEEL_PATH): $(MODULES) $(DOCS) Makefile
	$(PYTHON) -m build
	$(PYTHON) -m twine check $@
