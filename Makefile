PYTHON      = python3
PIP         = pip3
MAIN        = main.py
MAP         ?= maps/challenger/01_the_impossible_dream.txt

GREEN   = \033[0;32m
YELLOW  = \033[0;33m
CYAN    = \033[0;36m
RESET   = \033[0m


all: run

install:
	@echo "$(CYAN)Installing dependencies...$(RESET)"
	$(PIP) install --break-system-packages -r requirements.txt
	@echo "$(GREEN)Dependencies installed.$(RESET)"

run:
	@echo "$(CYAN)Running simulation: $(MAP)$(RESET)"
	$(PYTHON) $(MAIN) $(MAP)


clean:
	@echo "$(YELLOW)Cleaning project...$(RESET)"
	find . -type d -name "__pycache__" -exec rm -rf {} + 2>/dev/null || true
	find . -type d -name ".mypy_cache" -exec rm -rf {} + 2>/dev/null || true
	find . -type f -name "*.pyc"       -delete 2>/dev/null || true
	find . -type f -name "*.pyo"       -delete 2>/dev/null || true
	find . -type f -name ".coverage"   -delete 2>/dev/null || true
	find . -type d -name ".pytest_cache" -exec rm -rf {} + 2>/dev/null || true
	@echo "$(GREEN)Clean done.$(RESET)"

lint:
	@echo "$(CYAN)Running flake8...$(RESET)"
	flake8 --exclude venv .
	@echo "$(CYAN)Running mypy...$(RESET)"
	mypy . \
		--warn-return-any \
		--warn-unused-ignores \
		--ignore-missing-imports \
		--disallow-untyped-defs \
		--check-untyped-defs
	@echo "$(GREEN)Lint passed.$(RESET)"

lint-strict:
	@echo "$(CYAN)Running flake8 (strict)...$(RESET)"
	flake8 --exclude venv .
	@echo "$(CYAN)Running mypy --strict...$(RESET)"
	mypy . --strict
	@echo "$(GREEN)Strict lint passed.$(RESET)"


.PHONY: all install run clean lint lint-strict