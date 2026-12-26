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
for i in 1 2 3 4 5; do
    seed ec-driver/connection.cpp 's/asio::bind_executor(one_thread, asio::use_future)/asio::use_future/' ec_driver_test 'AConnection.IsOpenedEveryTime'
done
for i in 1 2 3 4 5; do "$(find build/windows -name ec_driver_test.exe)" "--gtest_filter=nothing" --gtest_brief=1; done
git diff --stat
