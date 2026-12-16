#include "debug.h"
#include "emu.h"
#include "gdb.h"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>

namespace {
const char *HOST = "127.0.0.1:5555";

struct Options {
  std::string image;
  std::string trace;
  uint64_t max_cycles = 10000000;
  bool difftest       = true;
  bool verbose        = false;
};

bool parseOptions(int argc, char **argv, Options &options) {
  for (int i = 1; i < argc; i++) {
    const std::string arg = argv[i];
    if (arg.rfind("-b", 0) == 0 && arg.size() > 2) {
      options.image = arg.substr(2);
    } else if (arg == "--image" && i + 1 < argc) {
      options.image = argv[++i];
    } else if (arg.rfind("-n", 0) == 0 && arg.size() > 2) {
      options.max_cycles = std::strtoull(arg.substr(2).c_str(), nullptr, 0);
    } else if (arg == "--cycles" && i + 1 < argc) {
      options.max_cycles = std::strtoull(argv[++i], nullptr, 0);
    } else if (arg.rfind("-t", 0) == 0 && arg.size() > 2) {
      options.trace = arg.substr(2);
    } else if (arg == "--trace" && i + 1 < argc) {
      options.trace = argv[++i];
    } else if (arg == "--no-diff") {
      options.difftest = false;
    } else if (arg == "--verbose") {
      options.verbose = true;
    } else if (arg == "--help") {
      std::printf("Usage: emu [-b<image>] [-n<cycles>] [-t<wave.fst>] "
                  "[--no-diff] [--verbose]\n");
      return false;
    } else {
      std::fprintf(stderr, "Unknown argument: %s\n", arg.c_str());
      return false;
    }
  }
  return true;
}

void printStats() {
  const uint64_t retired = emu_retired();
  const uint64_t cycles  = emu_cycles();
  const uint64_t branches = emu_branches();
  const double ipc = cycles ? static_cast<double>(retired) / cycles : 0.0;
  const double miss_rate =
      branches ? static_cast<double>(emu_branch_misses()) / branches : 0.0;
  INFO("Simulation PASSED: %llu instructions in %llu cycles",
       static_cast<unsigned long long>(retired),
       static_cast<unsigned long long>(cycles));
  INFO("IPC: %llu / %llu = %.4f",
       static_cast<unsigned long long>(retired),
       static_cast<unsigned long long>(cycles), ipc);
  INFO("Branch miss: %llu / %llu = %.4f",
       static_cast<unsigned long long>(emu_branch_misses()),
       static_cast<unsigned long long>(branches), miss_rate);
}
} // namespace

int main(int argc, char **argv) {
  Options options;
  if (!parseOptions(argc, argv, options))
    return 2;

  std::printf("\33[1;36m====== Hamshot ======\33[0m\n");

  std::string error;
  if (!emu_init(options.trace, error)) {
    ERR("Cannot initialize emulator: %s", error.c_str());
    return 2;
  }
  INFO("Emulator Initialized");

  if (!options.image.empty()) {
    INFO("Run Emulator in batch mode with image '%s'", options.image.c_str());
    EmuRunOptions runOptions{options.max_cycles, options.difftest,
                             options.verbose};
    if (!emu_run(options.image, runOptions, error)) {
      ERR("Simulation FAILED at cycle %llu: %s",
          static_cast<unsigned long long>(emu_cycles()), error.c_str());
      emu_finish();
      return 1;
    }
    printStats();
  } else {
    INFO("GDB Server running at %s", HOST);
    target_ops ops = gdb_get_ops();
    gdbstub_t handle;
    if (!gdbstub_init(&handle, &ops,
                      (arch_info_t){
                          .target_desc = (char *)TARGET_RV32,
                          .smp = 1,
                          .reg_num = 33,
                      },
                      (char *)HOST)) {
      ERR("Cannot establish gdb server at %s", HOST);
      emu_finish();
      return 1;
    }
    INFO("GDB Connected");
    if (!gdbstub_run(&handle, nullptr)) {
      ERR("Cannot run gdb server at %s", HOST);
      emu_finish();
      return 1;
    }
    gdbstub_close(&handle);
    INFO("GDB disconnected, Cleaning up");
  }

  INFO("Emu Cleaning Up");
  emu_finish();
  std::printf("\33[1;36m===================\33[0m\n");
  return 0;
}
