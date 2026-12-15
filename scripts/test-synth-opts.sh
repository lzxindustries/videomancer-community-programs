#!/bin/bash
set -eu

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT

cp "$root/build_programs.sh" "$tmp/build_programs.sh"
sdk="$tmp/videomancer-sdk"
mkdir -p "$sdk/build/oss-cad-suite/bin" "$sdk/fpga/hardware/rev_b/config"
cat > "$sdk/build/oss-cad-suite/environment" <<'EOF'
export PATH="$PWD/bin:$PATH"
EOF
cat > "$sdk/build/oss-cad-suite/bin/make" <<'EOF'
#!/bin/bash
printf '%s\n' "${SYNTH_OPTS-}" >> "$TEST_LOG"
exit 1
EOF
chmod +x "$sdk/build/oss-cad-suite/bin/make"
cat > "$sdk/fpga/hardware/rev_b/config/hardware.toml" <<'EOF'
[hardware]
platform = "ice40"
device = "hx4k"
package = "tq144"
EOF

for name in first second third; do
    mkdir -p "$tmp/programs/test/$name"
    cat > "$tmp/programs/test/$name/$name.toml" <<'EOF'
[program]
hardware_compatibility = ["rev_b"]
core = "yuv444_30b"
EOF
done
printf '\n[firmware]\nsynth_opts = "-abc2"\n' >> "$tmp/programs/test/first/first.toml"
printf '\n[firmware]\nsynth_opts = "-abc9"\n' >> "$tmp/programs/test/third/third.toml"

run_test() {
    local fallback="$1"
    local log="$tmp/make.log"
    : > "$log"
    if env TEST_LOG="$log" SYNTH_OPTS="$fallback" bash "$tmp/build_programs.sh" test > "$tmp/build.log" 2>&1; then
        echo "Expected the mocked make commands to fail" >&2
        exit 1
    fi
    printf '%s\n' '-abc2' "$fallback" '-abc9' > "$tmp/expected.log"
    if ! diff -u "$tmp/expected.log" "$log"; then
        cat "$tmp/build.log" >&2
        exit 1
    fi
}

run_test ""
run_test "-caller-option"
echo "Per-program synthesis options and caller defaults: PASS"
