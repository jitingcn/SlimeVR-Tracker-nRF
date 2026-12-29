#ifndef HOST_ZEPHYR_LOG_H
#define HOST_ZEPHYR_LOG_H
#define LOG_LEVEL_DBG 0
#define LOG_MODULE_REGISTER(...)
#define LOG_DBG(...) do { } while (0)
#define LOG_INF(...) do { } while (0)
static inline void host_log_warn(const char *fmt, ...) { (void)fmt; }
#define LOG_WRN(...) host_log_warn(__VA_ARGS__)
#define LOG_ERR(...) do { } while (0)
#define LOG_HEXDUMP_DBG(...) do { } while (0)
#endif
