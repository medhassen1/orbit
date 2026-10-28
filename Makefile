.PHONY: all build test asan measure claims bench examples install-check clean run

all: build

build:
	cmake -S . -B build -DORBIT_WERROR=ON >/dev/null
	cmake --build build -j

test: build
	./build/orbit_tests

asan:
	cmake -S . -B build-asan -DORBIT_SANITIZE=ON -DORBIT_WERROR=ON -DCMAKE_BUILD_TYPE=Debug >/dev/null
	cmake --build build-asan -j
	./build-asan/orbit_tests

claims: build
	./build/orbit_measure check --scenes scenes

bench: build
	./build/orbit_bench all

examples: build
	for e in build/example_*; do echo "== $$e"; $$e || exit 1; done

install-check: build
	scripts/check_install.sh build

measure: build
	./build/orbit_measure all --scenes scenes

run: build
	./build/orbit scenes/stack.txt --steps 300 --ascii

clean:
	rm -rf build build-asan out frames
