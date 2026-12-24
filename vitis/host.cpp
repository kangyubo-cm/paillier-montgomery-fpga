#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

#include <boost/multiprecision/cpp_int.hpp>

#include <xrt/xrt_bo.h>
#include <xrt/xrt_device.h>
#include <xrt/xrt_kernel.h>

using boost::multiprecision::cpp_int;

static void dump_words_hex(const uint64_t* p, size_t n, const char* label) {
  std::cout << label << " = ";
  for (size_t i = 0; i < n; ++i) {
    std::cout << "0x" << std::hex << p[i];
    if (i + 1 != n) std::cout << ", ";
  }
  std::cout << std::dec << "\n";
}

static cpp_int words_to_cpp_int_le(const uint64_t* w, size_t n_words) {
  cpp_int x = 0;
  for (size_t i = 0; i < n_words; ++i) {
    cpp_int limb = w[i];
    x += (limb << (64 * i));
  }
  return x;
}

static void cpp_int_to_words_le(cpp_int v, uint64_t* w, size_t n_words) {
  for (size_t i = 0; i < n_words; ++i) {
    w[i] = static_cast<uint64_t>(v & cpp_int(0xFFFFFFFFFFFFFFFFULL));
    v >>= 64;
  }
}

static cpp_int rand_cpp_int(uint64_t& s) {
  // simple LCG for determinism
  s = s * 6364136223846793005ULL + 1ULL;
  cpp_int v = 0;
  for (int i = 0; i < 8; ++i) {
    s = s * 6364136223846793005ULL + 1ULL;
    v |= (cpp_int(s) << (64 * i));
  }
  return v;
}

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "Usage: " << argv[0] << " <xclbin> [num_ops]\n";
    return 1;
  }

  const std::string xclbin_path = argv[1];
  const uint32_t num_ops = (argc >= 3) ? static_cast<uint32_t>(std::stoul(argv[2])) : 1;

  constexpr size_t IN_WORDS_PER_OP = 32;  // 4 * 512-bit
  constexpr size_t OUT_WORDS_PER_OP = 8;  // 1 * 512-bit
  constexpr int WIDTH_BITS = 512;

  const size_t in_words = static_cast<size_t>(num_ops) * IN_WORDS_PER_OP;
  const size_t out_words = static_cast<size_t>(num_ops) * OUT_WORDS_PER_OP;

  try {
    auto device = xrt::device(0);
    auto uuid = device.load_xclbin(xclbin_path);
    auto krnl = xrt::kernel(device, uuid, "krnl_paillier");

    auto in_bo = xrt::bo(device, in_words * sizeof(uint64_t), krnl.group_id(0));
    auto out_bo = xrt::bo(device, out_words * sizeof(uint64_t), krnl.group_id(1));

    std::vector<uint64_t> in(in_words);
    std::vector<uint64_t> out(out_words, 0);

    // Build valid Paillier test vectors for each op
    uint64_t seed = 0xC0FFEE123456789ULL;
    for (uint32_t op = 0; op < num_ops; ++op) {
      size_t base = static_cast<size_t>(op) * IN_WORDS_PER_OP;

      // choose 256-bit odd n
      cpp_int n = rand_cpp_int(seed) & ((cpp_int(1) << 256) - 1);
      n |= 1; // make odd
      cpp_int n2 = n * n; // 512-bit

      cpp_int R = cpp_int(1) << WIDTH_BITS;
      cpp_int r2 = (R * R) % n2;

      cpp_int c1 = rand_cpp_int(seed) % n2;
      cpp_int c2 = rand_cpp_int(seed) % n2;

      // pack as 512-bit little-endian words
      cpp_int_to_words_le(c1, &in[base + 0 * 8], 8);
      cpp_int_to_words_le(c2, &in[base + 1 * 8], 8);
      cpp_int_to_words_le(n2, &in[base + 2 * 8], 8);
      cpp_int_to_words_le(r2, &in[base + 3 * 8], 8);

      // store expected (software) result in tail of output buffer for comparison later
      cpp_int expected = (c1 * c2) % n2;
      // reuse out area to keep expected in host memory
      cpp_int_to_words_le(expected, &out[op * OUT_WORDS_PER_OP], 8);
    }

    // Save expected for compare
    std::vector<uint64_t> expected = out;

    in_bo.write(in.data());
    in_bo.sync(XCL_BO_SYNC_BO_TO_DEVICE);

    auto run = krnl(in_bo, out_bo, num_ops);
    run.wait();

    out_bo.sync(XCL_BO_SYNC_BO_FROM_DEVICE);
    out_bo.read(out.data());

    bool ok = true;
    for (uint32_t op = 0; op < num_ops; ++op) {
      const uint64_t* got = &out[op * OUT_WORDS_PER_OP];
      const uint64_t* exp = &expected[op * OUT_WORDS_PER_OP];
      if (!std::equal(got, got + OUT_WORDS_PER_OP, exp)) {
        ok = false;
        std::cout << "OP" << op << " MISMATCH\n";
        dump_words_hex(exp, 8, "EXP");
        dump_words_hex(got, 8, "GOT");
      }
    }

    if (ok) {
      dump_words_hex(out.data(), std::min<size_t>(8, out.size()), "OUT[0]");
      std::cout << "PASS\n";
    } else {
      std::cout << "FAIL\n";
      return 3;
    }
  } catch (const std::exception& e) {
    std::cerr << e.what() << "\n";
    return 2;
  }

  return 0;
}
