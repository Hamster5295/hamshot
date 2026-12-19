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
  uint64_t max_cycles = 0; // 0 means unlimited
  bool difftest       = true;
  bool verbose        = false;
  bool stats          = false;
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
    } else if (arg == "--stats") {
      options.stats = true;
    } else if (arg == "--help") {
      std::printf("Usage: emu [-b<image>] [-n<cycles>] [-t<wave.fst>] "
                  "[--no-diff] [--verbose] [--stats]\n"
                  "  -n<cycles>   cycle limit (default: unlimited)\n");
      return false;
    } else {
      std::fprintf(stderr, "Unknown argument: %s\n", arg.c_str());
      return false;
    }
  }
  return true;
}

void printStats(bool detailed) {
  const EmuStats stats = emu_stats();
  const uint64_t retired = stats.retired;
  const uint64_t cycles  = stats.cycles;
  const double ipc = cycles ? static_cast<double>(retired) / cycles : 0.0;
  const double miss_rate = stats.branches
      ? static_cast<double>(stats.branch_misses) / stats.branches
      : 0.0;
  INFO("Simulation PASSED: %llu instructions in %llu cycles",
       static_cast<unsigned long long>(retired),
       static_cast<unsigned long long>(cycles));
  INFO("IPC: %llu / %llu = %.4f",
       static_cast<unsigned long long>(retired),
       static_cast<unsigned long long>(cycles), ipc);
  INFO("Branch miss: %llu / %llu = %.4f",
       static_cast<unsigned long long>(stats.branch_misses),
       static_cast<unsigned long long>(stats.branches), miss_rate);
  const uint64_t cache_hits = stats.icache_hits + stats.dcache_hits;
  const uint64_t cache_total =
      cache_hits + stats.icache_misses + stats.dcache_misses;
  const double cache_hit_rate =
      cache_total ? static_cast<double>(cache_hits) / cache_total : 0.0;
  INFO("L1 cache hit rate: %llu / %llu = %.2f%%",
       static_cast<unsigned long long>(cache_hits),
       static_cast<unsigned long long>(cache_total),
       100.0 * cache_hit_rate);
  if (!detailed)
    return;

  const auto pct = [cycles](uint64_t v) {
    return cycles ? 100.0 * static_cast<double>(v) / cycles : 0.0;
  };
  const auto perCycle = [cycles](uint64_t v) {
    return cycles ? static_cast<double>(v) / cycles : 0.0;
  };
  INFO("Detailed performance stats:");
  INFO("  Dispatch: %llu instructions (%.3f/cycle)",
       static_cast<unsigned long long>(stats.dispatches),
       perCycle(stats.dispatches));
  INFO("  Issue:    %llu instructions (%.3f/cycle) [v0=%llu v1=%llu]",
       static_cast<unsigned long long>(stats.issues),
       perCycle(stats.issues),
       static_cast<unsigned long long>(stats.issue0),
       static_cast<unsigned long long>(stats.issue1));
  INFO("  Branch:   %llu resolved, %llu misses, %llu redirects [br=%llu jal=%llu jalr=%llu]",
       static_cast<unsigned long long>(stats.branches),
       static_cast<unsigned long long>(stats.branch_misses),
       static_cast<unsigned long long>(stats.redirects),
       static_cast<unsigned long long>(stats.branch_miss_branch),
       static_cast<unsigned long long>(stats.branch_miss_jal),
       static_cast<unsigned long long>(stats.branch_miss_jalr));
  const uint64_t i_total = stats.icache_hits + stats.icache_misses;
  const uint64_t d_total = stats.dcache_hits + stats.dcache_misses;
  const double i_hit = i_total ? static_cast<double>(stats.icache_hits) / i_total : 0.0;
  const double d_hit = d_total ? static_cast<double>(stats.dcache_hits) / d_total : 0.0;
  INFO("  I-Cache:  %llu hits / %llu accesses = %.2f%%",
       static_cast<unsigned long long>(stats.icache_hits),
       static_cast<unsigned long long>(i_total), 100.0 * i_hit);
  INFO("  D-Cache:  %llu hits / %llu accesses = %.2f%%",
       static_cast<unsigned long long>(stats.dcache_hits),
       static_cast<unsigned long long>(d_total), 100.0 * d_hit);
  INFO("  BIU:      %llu requests, %llu write beats, %llu response beats",
       static_cast<unsigned long long>(stats.biu_reqs),
       static_cast<unsigned long long>(stats.biu_wdata_beats),
       static_cast<unsigned long long>(stats.biu_resp_beats));
  INFO("  Stalls:   fetch-empty=%llu (%.1f%%), rob-full=%llu (%.1f%%)",
       static_cast<unsigned long long>(stats.stall_fetch_empty),
       pct(stats.stall_fetch_empty),
       static_cast<unsigned long long>(stats.stall_rob_full),
       pct(stats.stall_rob_full));
  INFO("            dependency=%llu (%.1f%%), serial=%llu (%.1f%%)",
       static_cast<unsigned long long>(stats.stall_dependency),
       pct(stats.stall_dependency),
       static_cast<unsigned long long>(stats.stall_serial),
       pct(stats.stall_serial));
  INFO("            mem-busy=%llu (%.1f%%), mdu-busy=%llu (%.1f%%)",
       static_cast<unsigned long long>(stats.stall_mem),
       pct(stats.stall_mem),
       static_cast<unsigned long long>(stats.stall_mdu),
       pct(stats.stall_mdu));
  INFO("            stage-load=%llu (%.1f%%), stage-async=%llu (%.1f%%), stage-store=%llu (%.1f%%)",
       static_cast<unsigned long long>(stats.stall_stage_load),
       pct(stats.stall_stage_load),
       static_cast<unsigned long long>(stats.stall_stage_async),
       pct(stats.stall_stage_async),
       static_cast<unsigned long long>(stats.stall_stage_store),
       pct(stats.stall_stage_store));
  INFO("            stall-struct=%llu (%.1f%%), stall-src-empty=%llu (%.1f%%)",
       static_cast<unsigned long long>(stats.stall_struct),
       pct(stats.stall_struct),
       static_cast<unsigned long long>(stats.stall_src_empty),
       pct(stats.stall_src_empty));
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
    printStats(options.stats);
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
