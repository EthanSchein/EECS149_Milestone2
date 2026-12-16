/* Coverage builds only (cfg/scripts/coverage.sh, -include): test_flight runs some scenarios in
 * forked children that leave with _exit(), which skips the profile runtime's atexit handler.
 * Write the child's counters first. */
#include <unistd.h>
int __llvm_profile_write_file(void);
static inline void cov_exit(int code) { __llvm_profile_write_file(); _exit(code); }
#define _exit cov_exit
