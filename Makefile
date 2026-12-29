.PHONY: setup pico-lint pico-test pico-uf2 android-lint android-test android-apk cli-check check clean

PICO_SDK_PATH ?= $(HOME)/.local/share/pico-sdk

setup:
	bash scripts/bootstrap_env.sh

pico-test:
	cmake -S pico -B pico/build-host -GNinja -DPICO_HOST_TESTS_ONLY=ON -DPICO_ENABLE_SANITIZERS=ON
	cmake --build pico/build-host
	ctest --test-dir pico/build-host --output-on-failure

pico-lint: pico-test
	clang-format --dry-run --Werror --style=file:pico/.clang-format \
		pico/include/balance_core.hpp pico/src/balance_core.cpp pico/src/main.cpp pico/tests/test_balance_core.cpp
	clang-tidy -p pico/build-host --config-file=pico/.clang-tidy \
		pico/src/balance_core.cpp pico/tests/test_balance_core.cpp
	cppcheck --enable=warning,performance,portability --error-exitcode=1 \
		--std=c++20 --inline-suppr --suppress=missingIncludeSystem \
		-Ipico/include pico/src/balance_core.cpp pico/src/main.cpp pico/tests/test_balance_core.cpp

pico-uf2:
	PICO_SDK_PATH="$(PICO_SDK_PATH)" cmake -S pico -B pico/build-uf2 -GNinja
	cmake --build pico/build-uf2

android-lint:
	cd android && ./gradlew ktlintCheck --no-daemon

android-test:
	cd android && ./gradlew testDebugUnitTest --no-daemon

android-apk:
	cd android && ./gradlew assembleDebug --no-daemon

cli-check:
	python3 -m py_compile tools/scooter_cli.py tools/test_scooter_cli.py
	python3 tools/scooter_cli.py --help >/dev/null
	PYTHONPATH=tools python3 -m unittest discover -s tools -p "test_*.py"
	ruff check tools/scooter_cli.py tools/test_scooter_cli.py
	mypy tools/scooter_cli.py tools/test_scooter_cli.py

check: pico-test pico-lint pico-uf2 android-lint android-test android-apk cli-check

clean:
	rm -rf pico/build-host pico/build-uf2 android/app/build android/build
