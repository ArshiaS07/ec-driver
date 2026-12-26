// Temporary: what the recorder library does on Windows.
#include "pl_record.hpp"

#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <print>
#include <string>
#include <vector>

using namespace pl::record;

int main() {
    const auto folder = std::filesystem::temp_directory_path() / "probe-files";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directory(folder);
    const auto path = folder / "a.bsr";
    {
        auto writer = Writer::create(path, "{}");
        if (!writer) return std::println("create: {}", writer.error()), 1;
        std::println("size of the file after create(): {}", std::filesystem::file_size(path));
        for (const std::size_t size : {5, 1024, 1401, 8192}) {
            const std::vector<std::byte> bytes(size, std::byte{7});
            const auto before = std::filesystem::file_size(path);
            if (const auto done = writer->write(std::chrono::steady_clock::now(), bytes); !done) std::println("{}", done.error());
            auto reader = Reader::open(path);
            int chunks = 0;
            if (reader) while (reader->next()) ++chunks;
            std::println("after a chunk of {:5} bytes the file has {:5} bytes more, and {} whole chunks", size, std::filesystem::file_size(path) - before, reader ? chunks : -1);
        }
        const std::vector<std::byte> bytes(1400, std::byte{7});
        const auto begin = std::chrono::steady_clock::now();
        for (int i = 0; i < 20000; ++i) std::ignore = writer->write(begin, bytes);
        std::println("{:.1f} us for a chunk of 1400 bytes", std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - begin).count() / 20000);
    }
    std::println("size at the end: {}", std::filesystem::file_size(path));
    std::println("over a file: {}", Writer::create(path, "{}").error());
    {
        const std::ofstream open(folder / "c", std::ios::binary);
        std::error_code error;
        const bool removed = std::filesystem::remove(folder / "c", error);
        std::println("removes an open file: {} {}", removed, error.message());
    }
    std::println("in no folder: {}", Writer::create(folder / "nowhere" / "a.bsr", "{}").error());
    std::println("no file to read: {}", Reader::open(folder / "b.bsr").error());
}
