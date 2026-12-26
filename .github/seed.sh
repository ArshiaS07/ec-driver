# Temporary: does a test notice when what Windows needs is taken away again? Run by Git Bash, in the environment of cl.
set -u
seed() {  # file, sed command, test program, filter
    cp "$1" kept.txt
    sed -i "$2" "$1"
    if cmp -s "$1" kept.txt; then echo "NOT SEEDED: $1: $2"; return; fi
    if cmake --build build/windows --target "$3" > build.txt 2>&1; then
        exe=$(find build/windows -name "$3.exe")
        if timeout 120 "$exe" "--gtest_filter=$4" > run.txt 2>&1; then echo "MISSED: $1: $2"; else echo "detected: $1: $2"; fi
        grep -E "error:|Which is|FAILED|exception|^\S.*connection" run.txt | sort -u | head -8 | sed 's/^/      /'
    else
        echo "DOES NOT BUILD: $1: $2"; tail -5 build.txt
    fi
    cp kept.txt "$1"
}
seed ec-driver/client.cpp '/socket_.shutdown/d' ec_driver_test 'AClient.*'
git diff --stat
