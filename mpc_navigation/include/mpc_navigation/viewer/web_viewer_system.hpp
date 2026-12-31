#pragma once

#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <sys/types.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace mpc_navigation {

  struct launch_file_info_t {
    std::string name;
    std::string path;
  };

  /**
   * @brief Expand a leading tilde (~) and common ROS workspace/home environment variables in a path
   * @param path Raw filesystem path that may contain '~', $HOME, $ROS_WORKSPACE, or $ROS_WS
   * @return Expanded filesystem path string
   */
  inline std::string expandHomePath(const std::string& path) {
    if (path.empty()) return path;
    std::string result = path;

    // Expand leading ~
    if (result == "~" || (result.size() >= 2 && result[0] == '~' && result[1] == '/')) {
      const char* home = std::getenv("HOME");
      if (home != nullptr && home[0] != '\0') {
        result = std::string(home) + result.substr(1);
      }
    }

    // Expand common environment variables ($ROS_WORKSPACE, $ROS_WS, $HOME)
    auto expand_var = [&](const std::string& token, const char* env_name) {
      const char* val = std::getenv(env_name);
      if (!val || val[0] == '\0') return;
      size_t pos = 0;
      while ((pos = result.find(token, pos)) != std::string::npos) {
        result.replace(pos, token.size(), val);
        pos += std::strlen(val);
      }
    };
    expand_var("${ROS_WORKSPACE}", "ROS_WORKSPACE");
    expand_var("$ROS_WORKSPACE", "ROS_WORKSPACE");
    expand_var("${ROS_WS}", "ROS_WS");
    expand_var("$ROS_WS", "ROS_WS");
    expand_var("${HOME}", "HOME");
    expand_var("$HOME", "HOME");
    return result;
  }

  /**
   * @brief Generate a local timestamp string formatted as YYYYMMDD_HHMMSS
   * @return Formatted timestamp string
   */
  inline std::string makeTimestampString() {
    auto now  = std::chrono::system_clock::now();
    auto t    = std::chrono::system_clock::to_time_t(now);
    std::tm tm_buf{};
    localtime_r(&t, &tm_buf);
    std::ostringstream ss;
    ss << std::put_time(&tm_buf, "%Y%m%d_%H%M%S");
    return ss.str();
  }

  /**
   * @brief Filter a rosbag prefix string to keep only alphanumeric, underscore, and hyphen characters
   * @param raw Unsanitized prefix string
   * @return Sanitized prefix safe for directory naming
   */
  inline std::string sanitizeBagPrefix(const std::string& raw) {
    std::string out;
    out.reserve(raw.size());
    for (char c : raw) {
      if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' || c == '-') {
        out.push_back(c);
      }
    }
    return out;
  }

  /**
   * @brief Check whether a filename has a ROS 2 launch file extension (.launch.py/xml/yaml/yml)
   * @param name Filename to check
   * @return True if the filename ends with a recognized ROS 2 launch suffix, false otherwise
   */
  inline bool isLaunchFilename(const std::string& name) {
    auto ends_with = [&](const std::string& suffix) {
      return name.size() > suffix.size() && name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0;
    };
    return ends_with(".launch.py") || ends_with(".launch.xml") || ends_with(".launch.yaml") || ends_with(".launch.yml");
  }

  /**
   * @brief Scan one or more directories (including symlink-install sources) for ROS 2 launch files
   * @param search_dirs List of directories to search for launch files
   * @return Sorted vector of discovered launch file descriptors, deduplicated by filename
   */
  inline std::vector<launch_file_info_t> scanLaunchFiles(const std::vector<std::string>& search_dirs) {
    namespace fs = std::filesystem;
    std::vector<fs::path> dirs_to_scan;

    for (const auto& d : search_dirs) {
      if (d.empty()) continue;
      fs::path p(expandHomePath(d));
      std::error_code ec;
      if (!fs::exists(p, ec) || !fs::is_directory(p, ec)) continue;

      // If symlink-install is used, also discover the underlying source launch directory
      // so newly added launch files appear immediately without rebuilding.
      for (const auto& entry : fs::directory_iterator(p, ec)) {
        std::error_code sym_ec;
        if (fs::is_symlink(entry.symlink_status(sym_ec))) {
          fs::path target = fs::read_symlink(entry.path(), sym_ec);
          if (!sym_ec) {
            if (target.is_relative()) {
              target = entry.path().parent_path() / target;
            }
            fs::path src_dir = target.parent_path();
            if (fs::exists(src_dir, sym_ec) && fs::is_directory(src_dir, sym_ec)) {
              dirs_to_scan.push_back(src_dir);
              break;
            }
          }
        }
      }
      dirs_to_scan.push_back(p);
    }

    std::vector<launch_file_info_t> results;
    std::set<std::string> seen_names;

    for (const auto& dir : dirs_to_scan) {
      std::error_code ec;
      if (!fs::exists(dir, ec) || !fs::is_directory(dir, ec)) continue;
      for (const auto& entry : fs::directory_iterator(dir, ec)) {
        if (!entry.is_regular_file(ec)) continue;
        std::string fname = entry.path().filename().string();
        if (!isLaunchFilename(fname)) continue;
        if (seen_names.insert(fname).second) {
          results.push_back({fname, fs::weakly_canonical(entry.path(), ec).string()});
        }
      }
    }

    std::sort(results.begin(), results.end(), [](const launch_file_info_t& a, const launch_file_info_t& b) { return a.name < b.name; });
    return results;
  }

  class ManagedProcess {
  public:
    using OutputCallback = std::function<void(const std::string& line)>;

    /**
     * @brief Default-construct an idle ManagedProcess
     */
    ManagedProcess() = default;

    /**
     * @brief Destroy the ManagedProcess, stopping any running child and joining the output thread
     */
    ~ManagedProcess() {
      stop(3000);
      joinOutputThread();
    }

    /**
     * @brief Deleted copy constructor (process handles cannot be copied)
     */
    ManagedProcess(const ManagedProcess&)            = delete;

    /**
     * @brief Deleted copy assignment operator (process handles cannot be copied)
     * @return Reference to this ManagedProcess
     */
    ManagedProcess& operator=(const ManagedProcess&) = delete;

    /**
     * @brief Set the callback invoked for each line read from the child's stdout/stderr
     * @param cb Line output callback function
     */
    void setOutputCallback(OutputCallback cb) {
      std::lock_guard<std::mutex> lock(mtx_);
      output_cb_ = std::move(cb);
    }

    /**
     * @brief Fork and execute a child process in its own process group with captured stdout/stderr
     * @param args Command and argument vector passed to execvp
     * @param label Short display label identifying the managed process
     * @param detail Additional detail string describing the invocation
     * @param err_msg Output string populated with an error message on failure
     * @return True if the child process was started successfully, false otherwise
     */
    bool start(const std::vector<std::string>& args, const std::string& label, const std::string& detail, std::string& err_msg) {
      joinOutputThread();

      std::lock_guard<std::mutex> lock(mtx_);
      reapIfExitedLocked();
      if (pid_ > 0) {
        err_msg = "Process is already running (" + label_ + ").";
        return false;
      }
      if (args.empty()) {
        err_msg = "Empty command arguments.";
        return false;
      }

      int pipefd[2] = {-1, -1};
      if (::pipe(pipefd) != 0) {
        err_msg = "Failed to create output pipe.";
        return false;
      }

      std::vector<char*> argv;
      argv.reserve(args.size() + 1);
      for (const auto& a : args) {
        argv.push_back(const_cast<char*>(a.c_str()));
      }
      argv.push_back(nullptr);

      long max_fd = ::sysconf(_SC_OPEN_MAX);
      if (max_fd < 256 || max_fd > 65536) max_fd = 4096;

      pid_t child = ::fork();
      if (child < 0) {
        ::close(pipefd[0]);
        ::close(pipefd[1]);
        err_msg = "Failed to fork child process.";
        return false;
      }

      if (child == 0) {
        // Put child in its own process group so stopping kills the whole launch/bag tree cleanly
        ::setpgid(0, 0);

        // Detach stdin from controlling TTY (/dev/null) so background children
        // (especially ros2 bag record's keyboard_handler) NEVER hang on SIGTTIN/SIGTTOU!
        int devnull = ::open("/dev/null", O_RDONLY);
        if (devnull >= 0) {
          ::dup2(devnull, STDIN_FILENO);
          if (devnull > 2) ::close(devnull);
        }

        // Capture stdout & stderr through pipe
        ::close(pipefd[0]);
        ::dup2(pipefd[1], STDOUT_FILENO);
        ::dup2(pipefd[1], STDERR_FILENO);
        if (pipefd[1] > 2) ::close(pipefd[1]);

        // Close all inherited FDs (HTTP/WS listening sockets on :8080/:8081/:8082, DDS sockets, etc.)
        for (int fd = 3; fd < static_cast<int>(max_fd); ++fd) {
          ::close(fd);
        }

        ::setenv("PYTHONUNBUFFERED", "1", 1);
        ::execvp(argv[0], argv.data());
        ::_exit(127);
      }

      ::close(pipefd[1]);
      ::setpgid(child, child);
      pid_        = child;
      start_time_ = std::chrono::steady_clock::now();
      label_      = label;
      detail_     = detail;
      last_error_.clear();

      int read_fd = pipefd[0];
      output_thread_ = std::thread([this, read_fd]() {
        char buf[1024];
        std::string pending;
        ssize_t n = 0;
        while ((n = ::read(read_fd, buf, sizeof(buf))) > 0) {
          pending.append(buf, static_cast<size_t>(n));
          size_t pos = 0;
          while ((pos = pending.find('\n')) != std::string::npos) {
            std::string line = pending.substr(0, pos);
            if (!line.empty() && line.back() == '\r') line.pop_back();
            pending.erase(0, pos + 1);
            if (!line.empty()) handleOutputLine(line);
          }
        }
        if (!pending.empty()) {
          handleOutputLine(pending);
        }
        ::close(read_fd);
      });

      return true;
    }

    /**
     * @brief Stop the running child process group via SIGINT, escalating to SIGTERM and SIGKILL
     * @param grace_ms Milliseconds to wait after SIGINT before escalating to SIGTERM
     * @return True if a running process was stopped, false if no process was running
     */
    bool stop(int grace_ms = 5000) {
      pid_t target_pid = -1;
      {
        std::lock_guard<std::mutex> lock(mtx_);
        reapIfExitedLocked();
        if (pid_ <= 0) {
          return false;
        }
        target_pid = pid_;
      }

      // 1. Send SIGCONT + SIGINT to process group (clean ROS 2 / rosbag2 shutdown)
      ::kill(-target_pid, SIGCONT);
      ::kill(-target_pid, SIGINT);
      if (waitForExit(target_pid, grace_ms)) {
        clearState(target_pid);
        return true;
      }

      // 2. Escalate to SIGTERM
      ::kill(-target_pid, SIGTERM);
      if (waitForExit(target_pid, 2000)) {
        clearState(target_pid);
        return true;
      }

      // 3. Force kill
      ::kill(-target_pid, SIGKILL);
      int status = 0;
      ::waitpid(target_pid, &status, 0);
      clearState(target_pid);
      return true;
    }

    /**
     * @brief Check whether the managed child process is currently running
     * @return True if the child process is still active, false otherwise
     */
    bool isRunning() {
      std::lock_guard<std::mutex> lock(mtx_);
      reapIfExitedLocked();
      return pid_ > 0;
    }

    /**
     * @brief Return the most recent output line captured from the child process
     * @return Last captured output line string
     */
    std::string getLastOutput() const {
      std::lock_guard<std::mutex> lock(mtx_);
      return last_error_;
    }

    struct status_t {
      bool running = false;
      std::string label;
      std::string detail;
      int elapsed_sec = 0;
    };

    /**
     * @brief Query the current running state, metadata, and elapsed runtime of the child process
     * @return Snapshot of the managed process status
     */
    status_t getStatus() {
      std::lock_guard<std::mutex> lock(mtx_);
      reapIfExitedLocked();
      status_t st;
      st.running = (pid_ > 0);
      if (st.running) {
        st.label       = label_;
        st.detail      = detail_;
        st.elapsed_sec = static_cast<int>(std::chrono::duration_cast<std::chrono::seconds>(std::chrono::steady_clock::now() - start_time_).count());
      }
      return st;
    }

  private:
    mutable std::mutex mtx_;
    pid_t pid_ = -1;
    std::chrono::steady_clock::time_point start_time_{};
    std::string label_;
    std::string detail_;
    std::string last_error_;
    OutputCallback output_cb_;
    std::thread output_thread_;

    /**
     * @brief Join the output reader thread if joinable and not called from the reader thread itself
     */
    void joinOutputThread() {
      if (output_thread_.joinable() && output_thread_.get_id() != std::this_thread::get_id()) {
        output_thread_.join();
      }
    }

    /**
     * @brief Record a captured child output line and forward it to the registered callback
     * @param line Single line of stdout/stderr text from the child process
     */
    void handleOutputLine(const std::string& line) {
      OutputCallback cb;
      {
        std::lock_guard<std::mutex> lock(mtx_);
        last_error_ = line;
        cb          = output_cb_;
      }
      if (cb) cb(line);
    }

    /**
     * @brief Non-blockingly reap the child process if it has exited; caller must hold mtx_
     */
    void reapIfExitedLocked() {
      if (pid_ <= 0) return;
      int status = 0;
      pid_t res  = ::waitpid(pid_, &status, WNOHANG);
      if (res == pid_ || res < 0) {
        pid_ = -1;
        label_.clear();
        detail_.clear();
      }
    }

    /**
     * @brief Poll waitpid until the target process exits or the timeout expires
     * @param pid Process ID to wait on
     * @param timeout_ms Maximum wait duration in milliseconds
     * @return True if the process exited before the deadline, false on timeout
     */
    static bool waitForExit(pid_t pid, int timeout_ms) {
      auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
      while (std::chrono::steady_clock::now() < deadline) {
        int status = 0;
        pid_t res  = ::waitpid(pid, &status, WNOHANG);
        if (res == pid || res < 0) {
          return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }
      return false;
    }

    /**
     * @brief Clear tracked process state if the current PID matches the expected PID
     * @param expected_pid Process ID expected to be cleared
     */
    void clearState(pid_t expected_pid) {
      std::lock_guard<std::mutex> lock(mtx_);
      if (pid_ == expected_pid) {
        pid_ = -1;
        label_.clear();
        detail_.clear();
      }
    }
  };

  /**
   * @brief Execute a shell command via popen and capture its combined stdout/stderr output
   * @param cmd Shell command string to run
   * @param output Output string populated with trimmed command output
   * @return Process exit code, or -1 if popen failed
   */
  inline int runCommandCapture(const std::string& cmd, std::string& output) {
    output.clear();
    std::string full_cmd = cmd + " 2>&1";
    FILE* fp             = ::popen(full_cmd.c_str(), "r");
    if (!fp) return -1;
    char buf[256];
    while (::fgets(buf, sizeof(buf), fp) != nullptr) {
      output += buf;
    }
    int status = ::pclose(fp);
    while (!output.empty() && (output.back() == '\n' || output.back() == '\r')) {
      output.pop_back();
    }
    return WIFEXITED(status) ? WEXITSTATUS(status) : status;
  }

  /**
   * @brief Execute a custom or fallback system shutdown/poweroff command
   * @param custom_cmd Optional custom shutdown command; if empty, standard poweroff commands are tried
   * @param out_msg Output status or error message describing the result
   * @return True if a shutdown command exited with status 0, false otherwise
   */
  inline bool executeShutdownCommand(const std::string& custom_cmd, std::string& out_msg) {
    std::string cmd_out;
    if (!custom_cmd.empty()) {
      int rc = runCommandCapture(custom_cmd, cmd_out);
      if (rc == 0) {
        out_msg = "Shutdown command executed: " + custom_cmd;
        return true;
      }
      out_msg = "Shutdown command failed (exit=" + std::to_string(rc) + "): " + custom_cmd + (cmd_out.empty() ? "" : " [" + cmd_out + "]");
      return false;
    }

    const std::vector<std::string> candidates = {
        "sudo -n /usr/sbin/shutdown -h now",
        "sudo -n /usr/sbin/poweroff",
        "sudo -n /usr/bin/systemctl poweroff",
        "systemctl poweroff --no-ask-password",
    };

    std::string last_err;
    for (const auto& cmd : candidates) {
      int rc = runCommandCapture(cmd, cmd_out);
      if (rc == 0) {
        out_msg = "System shutdown initiated via: " + cmd;
        return true;
      }
      if (!cmd_out.empty()) {
        last_err = cmd + " -> " + cmd_out;
      }
    }

    out_msg = "Failed to execute shutdown (permission denied).";
    if (!last_err.empty()) {
      out_msg += " Last error: " + last_err;
    }
    return false;
  }

  struct system_metrics_t {
    double cpu_percent         = 0.0;
    std::vector<double> cpu_cores;
    double mem_used_mb         = 0.0;
    double mem_total_mb        = 0.0;
    double mem_percent         = 0.0;
    bool has_temp              = false;
    double cpu_temp_c          = 0.0;
    double load_1m             = 0.0;
    double load_5m             = 0.0;
    double load_15m            = 0.0;
    double disk_free_gb        = 0.0;
    double disk_total_gb       = 0.0;
    double disk_used_percent   = 0.0;
  };

  class SystemMonitor {
  public:
    /**
     * @brief Sample CPU, memory, thermal, load average, and disk usage metrics
     * @param disk_path Filesystem path used to query disk capacity and free space
     * @return Snapshot of sampled system metrics
     */
    system_metrics_t sample(const std::string& disk_path = "~") {
      std::lock_guard<std::mutex> lock(mtx_);
      system_metrics_t m;
      sampleCpuLocked(m);
      sampleMemory(m);
      sampleTemperature(m);
      sampleLoadAvg(m);
      sampleDisk(m, disk_path);
      return m;
    }

  private:
    struct cpu_times_t {
      uint64_t idle  = 0;
      uint64_t total = 0;
    };

    std::mutex mtx_;
    bool has_prev_cpu_ = false;
    cpu_times_t prev_total_cpu_;
    std::vector<cpu_times_t> prev_core_cpus_;

    /**
     * @brief Parse a single /proc/stat CPU jiffies line into idle and total tick counts
     * @param line Line read from /proc/stat starting with "cpu"
     * @param out Output struct populated with idle and total CPU ticks
     * @return True if the line was parsed successfully, false otherwise
     */
    static bool parseCpuLine(const std::string& line, cpu_times_t& out) {
      std::istringstream iss(line);
      std::string label;
      uint64_t user = 0, nice = 0, system = 0, idle = 0, iowait = 0, irq = 0, softirq = 0, steal = 0;
      if (!(iss >> label >> user >> nice >> system >> idle)) return false;
      iss >> iowait >> irq >> softirq >> steal;
      out.idle  = idle + iowait;
      out.total = user + nice + system + idle + iowait + irq + softirq + steal;
      return true;
    }

    /**
     * @brief Compute CPU utilization percentage between two consecutive tick snapshots
     * @param prev Previous CPU tick snapshot
     * @param curr Current CPU tick snapshot
     * @return CPU usage percentage clamped to [0.0, 100.0]
     */
    static double computeCpuPercent(const cpu_times_t& prev, const cpu_times_t& curr) {
      if (curr.total <= prev.total) return 0.0;
      uint64_t d_total = curr.total - prev.total;
      uint64_t d_idle  = (curr.idle >= prev.idle) ? (curr.idle - prev.idle) : 0;
      if (d_idle >= d_total) return 0.0;
      return std::clamp(100.0 * static_cast<double>(d_total - d_idle) / static_cast<double>(d_total), 0.0, 100.0);
    }

    /**
     * @brief Read /proc/stat and populate total and per-core CPU utilization; caller must hold mtx_
     * @param m Metrics struct to populate with CPU percentages
     */
    void sampleCpuLocked(system_metrics_t& m) {
      std::ifstream ifs("/proc/stat");
      if (!ifs) return;

      std::string line;
      cpu_times_t curr_total{};
      bool got_total = false;
      std::vector<cpu_times_t> curr_cores;

      while (std::getline(ifs, line)) {
        if (line.rfind("cpu ", 0) == 0) {
          got_total = parseCpuLine(line, curr_total);
        } else if (line.rfind("cpu", 0) == 0 && line.size() > 3 && line[3] >= '0' && line[3] <= '9') {
          cpu_times_t core{};
          if (parseCpuLine(line, core)) {
            curr_cores.push_back(core);
          }
        } else if (got_total) {
          break;
        }
      }

      if (!got_total) return;

      if (has_prev_cpu_) {
        m.cpu_percent = computeCpuPercent(prev_total_cpu_, curr_total);
        m.cpu_cores.resize(curr_cores.size(), 0.0);
        for (size_t i = 0; i < curr_cores.size(); ++i) {
          if (i < prev_core_cpus_.size()) {
            m.cpu_cores[i] = computeCpuPercent(prev_core_cpus_[i], curr_cores[i]);
          }
        }
      } else {
        m.cpu_cores.assign(curr_cores.size(), 0.0);
      }

      prev_total_cpu_ = curr_total;
      prev_core_cpus_ = std::move(curr_cores);
      has_prev_cpu_   = true;
    }

    /**
     * @brief Read /proc/meminfo and populate total, used, and percentage memory metrics
     * @param m Metrics struct to populate with memory usage
     */
    static void sampleMemory(system_metrics_t& m) {
      std::ifstream ifs("/proc/meminfo");
      if (!ifs) return;

      uint64_t total_kb = 0, avail_kb = 0, free_kb = 0, buffers_kb = 0, cached_kb = 0;
      bool has_avail = false;
      std::string key;
      uint64_t val = 0;
      std::string unit;

      while (ifs >> key >> val) {
        std::getline(ifs, unit);
        if (key == "MemTotal:")
          total_kb = val;
        else if (key == "MemAvailable:") {
          avail_kb  = val;
          has_avail = true;
        } else if (key == "MemFree:")
          free_kb = val;
        else if (key == "Buffers:")
          buffers_kb = val;
        else if (key == "Cached:")
          cached_kb = val;
      }

      if (total_kb == 0) return;
      if (!has_avail) {
        avail_kb = free_kb + buffers_kb + cached_kb;
      }
      uint64_t used_kb = (total_kb > avail_kb) ? (total_kb - avail_kb) : 0;
      m.mem_total_mb   = static_cast<double>(total_kb) / 1024.0;
      m.mem_used_mb    = static_cast<double>(used_kb) / 1024.0;
      m.mem_percent    = std::clamp(100.0 * static_cast<double>(used_kb) / static_cast<double>(total_kb), 0.0, 100.0);
    }

    /**
     * @brief Read Linux thermal zones under /sys/class/thermal to determine CPU temperature
     * @param m Metrics struct to populate with temperature data if available
     */
    static void sampleTemperature(system_metrics_t& m) {
      namespace fs = std::filesystem;
      std::error_code ec;
      const fs::path base("/sys/class/thermal");
      if (!fs::exists(base, ec) || !fs::is_directory(base, ec)) return;

      double fallback_temp = -1.0;
      for (const auto& entry : fs::directory_iterator(base, ec)) {
        std::string name = entry.path().filename().string();
        if (name.rfind("thermal_zone", 0) != 0) continue;

        std::ifstream temp_ifs(entry.path() / "temp");
        double raw_temp = 0.0;
        if (!(temp_ifs >> raw_temp) || raw_temp <= 0.0) continue;
        double temp_c = (raw_temp > 1000.0) ? (raw_temp / 1000.0) : raw_temp;
        if (temp_c < 1.0 || temp_c > 150.0) continue;

        if (fallback_temp < 0.0) fallback_temp = temp_c;

        std::ifstream type_ifs(entry.path() / "type");
        std::string zone_type;
        if (std::getline(type_ifs, zone_type)) {
          if (zone_type.find("cpu") != std::string::npos || zone_type.find("x86_pkg") != std::string::npos ||
              zone_type.find("soc") != std::string::npos || zone_type.find("coretemp") != std::string::npos ||
              zone_type.find("k10temp") != std::string::npos) {
            m.has_temp   = true;
            m.cpu_temp_c = temp_c;
            return;
          }
        }
      }

      if (fallback_temp >= 0.0) {
        m.has_temp   = true;
        m.cpu_temp_c = fallback_temp;
      }
    }

    /**
     * @brief Read 1-, 5-, and 15-minute system load averages from /proc/loadavg
     * @param m Metrics struct to populate with load averages
     */
    static void sampleLoadAvg(system_metrics_t& m) {
      std::ifstream ifs("/proc/loadavg");
      if (!ifs) return;
      ifs >> m.load_1m >> m.load_5m >> m.load_15m;
    }

    /**
     * @brief Query filesystem capacity and free space for the nearest existing ancestor of disk_path
     * @param m Metrics struct to populate with disk usage in GiB and percentage
     * @param disk_path Target filesystem path to check
     */
    static void sampleDisk(system_metrics_t& m, const std::string& disk_path) {
      namespace fs = std::filesystem;
      fs::path target(expandHomePath(disk_path.empty() ? "~" : disk_path));
      std::error_code ec;
      while (!target.empty() && !fs::exists(target, ec)) {
        fs::path parent = target.parent_path();
        if (parent == target) break;
        target = parent;
      }
      if (target.empty() || !fs::exists(target, ec)) {
        target = "/";
      }
      auto si = fs::space(target, ec);
      if (ec || si.capacity == 0) return;

      constexpr double kGiB = 1024.0 * 1024.0 * 1024.0;
      m.disk_total_gb       = static_cast<double>(si.capacity) / kGiB;
      m.disk_free_gb        = static_cast<double>(si.available) / kGiB;
      double used           = (si.capacity > si.available) ? static_cast<double>(si.capacity - si.available) : 0.0;
      m.disk_used_percent   = std::clamp(100.0 * used / static_cast<double>(si.capacity), 0.0, 100.0);
    }
  };

  struct rosbag_entry_t {
    std::string name;
    std::string path;
    std::string storage_type = "unknown";
    std::string modified_str;
    int64_t mtime_epoch      = 0;
    uint64_t size_bytes      = 0;
    size_t file_count        = 0;
    bool has_metadata        = false;
    bool is_recording        = false;
  };

  /**
   * @brief Convert a filesystem file_time_type to a local formatted timestamp string and Unix epoch seconds
   * @param ftime Filesystem timestamp to format
   * @param out_epoch Output Unix timestamp in seconds
   * @return Formatted local time string (YYYY-MM-DD HH:MM:SS)
   */
  inline std::string formatFileTime(const std::filesystem::file_time_type& ftime, int64_t& out_epoch) {
    using namespace std::chrono;
    auto sctp = time_point_cast<system_clock::duration>(ftime - std::filesystem::file_time_type::clock::now() + system_clock::now());
    std::time_t tt = system_clock::to_time_t(sctp);
    out_epoch      = static_cast<int64_t>(tt);
    std::tm tm_buf{};
    localtime_r(&tt, &tm_buf);
    std::ostringstream ss;
    ss << std::put_time(&tm_buf, "%Y-%m-%d %H:%M:%S");
    return ss.str();
  }

  /**
   * @brief Scan a directory for rosbag subdirectories and collect their size, file count, and storage type
   * @param dir_raw Base directory path to scan (defaults to "~/rosbag" if empty)
   * @param active_recording_path Optional canonical path of a bag currently being recorded
   * @return Vector of discovered rosbag entries sorted newest-first
   */
  inline std::vector<rosbag_entry_t> scanRosbags(const std::string& dir_raw, const std::string& active_recording_path = "") {
    namespace fs = std::filesystem;
    std::vector<rosbag_entry_t> out;

    fs::path base(expandHomePath(dir_raw.empty() ? "~/rosbag" : dir_raw));
    std::error_code ec;
    if (!fs::exists(base, ec) || !fs::is_directory(base, ec)) {
      return out;
    }

    fs::path active_canon;
    if (!active_recording_path.empty()) {
      active_canon = fs::weakly_canonical(fs::path(active_recording_path), ec);
    }

    for (const auto& entry : fs::directory_iterator(base, ec)) {
      std::error_code item_ec;
      if (!entry.is_directory(item_ec)) continue;

      rosbag_entry_t info;
      info.name = entry.path().filename().string();
      if (info.name.empty() || info.name[0] == '.') continue;
      info.path = fs::weakly_canonical(entry.path(), item_ec).string();

      if (!active_canon.empty() && fs::path(info.path) == active_canon) {
        info.is_recording = true;
      }

      auto lwt = fs::last_write_time(entry.path(), item_ec);
      if (!item_ec) {
        info.modified_str = formatFileTime(lwt, info.mtime_epoch);
      }

      // Compute recursive size, file count, and detect rosbag storage type
      for (const auto& sub : fs::recursive_directory_iterator(entry.path(), fs::directory_options::skip_permission_denied, item_ec)) {
        std::error_code f_ec;
        if (!sub.is_regular_file(f_ec)) continue;
        info.file_count++;
        uint64_t sz = sub.file_size(f_ec);
        if (!f_ec) info.size_bytes += sz;

        std::string fname = sub.path().filename().string();
        std::string ext   = sub.path().extension().string();
        if (fname == "metadata.yaml") {
          info.has_metadata = true;
        } else if (ext == ".mcap") {
          info.storage_type = "mcap";
        } else if (ext == ".db3") {
          if (info.storage_type == "unknown") info.storage_type = "sqlite3";
        }
      }

      out.push_back(std::move(info));
    }

    std::sort(out.begin(), out.end(), [](const rosbag_entry_t& a, const rosbag_entry_t& b) {
      if (a.mtime_epoch != b.mtime_epoch) return a.mtime_epoch > b.mtime_epoch;
      return a.name > b.name;
    });
    return out;
  }

  /**
   * @brief Safely delete a rosbag subdirectory after verifying path containment and recording status
   * @param base_dir_raw Base rosbag directory path (defaults to "~/rosbag" if empty)
   * @param bag_name Direct child directory name of the rosbag to delete
   * @param active_recording_path Path of any currently active recording to protect from deletion
   * @param freed_bytes Output count of bytes freed by deleting the directory
   * @param err_msg Output error message populated on failure
   * @return True if the rosbag directory was deleted, false otherwise
   */
  inline bool deleteRosbagDirectory(const std::string& base_dir_raw, const std::string& bag_name, const std::string& active_recording_path,
                                    uint64_t& freed_bytes, std::string& err_msg) {
    namespace fs = std::filesystem;
    freed_bytes  = 0;

    if (bag_name.empty() || bag_name == "." || bag_name == ".." || bag_name.find('/') != std::string::npos ||
        bag_name.find('\\') != std::string::npos || bag_name.find("..") != std::string::npos) {
      err_msg = "Invalid rosbag name: " + bag_name;
      return false;
    }

    std::error_code ec;
    fs::path base_canon = fs::weakly_canonical(fs::path(expandHomePath(base_dir_raw.empty() ? "~/rosbag" : base_dir_raw)), ec);
    if (ec || !fs::exists(base_canon, ec) || !fs::is_directory(base_canon, ec)) {
      err_msg = "Rosbag directory does not exist: " + base_dir_raw;
      return false;
    }

    fs::path target = fs::weakly_canonical(base_canon / bag_name, ec);
    if (ec || !fs::exists(target, ec) || !fs::is_directory(target, ec)) {
      err_msg = "Rosbag not found: " + bag_name;
      return false;
    }

    // Strict containment check: target must be a direct child of base_canon
    if (target.parent_path() != base_canon) {
      err_msg = "Refused to delete path outside rosbag directory: " + bag_name;
      return false;
    }

    if (!active_recording_path.empty()) {
      fs::path active_canon = fs::weakly_canonical(fs::path(active_recording_path), ec);
      if (!ec && target == active_canon) {
        err_msg = "Cannot delete rosbag while it is being recorded: " + bag_name;
        return false;
      }
    }

    for (const auto& sub : fs::recursive_directory_iterator(target, fs::directory_options::skip_permission_denied, ec)) {
      std::error_code f_ec;
      if (sub.is_regular_file(f_ec)) {
        uint64_t sz = sub.file_size(f_ec);
        if (!f_ec) freed_bytes += sz;
      }
    }

    fs::remove_all(target, ec);
    if (ec) {
      err_msg = "Failed to delete '" + bag_name + "': " + ec.message();
      return false;
    }
    return true;
  }

  // =========================================================================
  // Data Logger (CSV) Scanner & Safe Deletion
  // =========================================================================
  struct data_log_file_t {
    std::string name;
    std::string modified_str;
    int64_t mtime_epoch = 0;
    uint64_t size_bytes = 0;
  };

  struct data_log_session_t {
    std::string name;
    std::string path;
    std::string modified_str;
    int64_t mtime_epoch = 0;
    uint64_t size_bytes = 0;
    size_t other_entries = 0;
    std::vector<data_log_file_t> files;
  };

  /**
   * @brief Validate that a filename or directory name is a safe direct child without path traversal or hidden prefix
   * @param name Candidate child entry name
   * @return True if the name is safe to join as a direct child path, false otherwise
   */
  inline bool isSafeChildName(const std::string& name) {
    if (name.empty() || name == "." || name == ".." || name[0] == '.') return false;
    if (name.find('/') != std::string::npos || name.find('\\') != std::string::npos ||
        name.find("..") != std::string::npos || name.find('\0') != std::string::npos) {
      return false;
    }
    return true;
  }

  /**
   * @brief Check case-insensitively whether a filename ends with the ".csv" extension
   * @param name Filename to inspect
   * @return True if the filename has a ".csv" suffix, false otherwise
   */
  inline bool isCsvFilename(const std::string& name) {
    if (name.size() <= 4) return false;
    std::string ext = name.substr(name.size() - 4);
    for (char& c : ext) {
      if (c >= 'A' && c <= 'Z') c = static_cast<char>(c - 'A' + 'a');
    }
    return ext == ".csv";
  }

  /**
   * @brief Resolve the default data_log directory from explicit config, package share path, or workspace env vars
   * @param configured_dir Explicitly configured directory path, returned directly if non-empty
   * @param pkg_share_dir Optional ROS package share directory used to infer the workspace root
   * @return Resolved data_log directory path
   */
  inline std::string resolveDefaultDataLogDir(const std::string& configured_dir, const std::string& pkg_share_dir = "") {
    if (!configured_dir.empty()) return configured_dir;
    namespace fs = std::filesystem;
    std::error_code ec;

    // Match mpc_3d.launch.py / mpc.launch.py workspace layout: <ws>/data_log
    if (!pkg_share_dir.empty()) {
      const std::string marker = "/install/mpc_navigation/share/mpc_navigation";
      size_t idx               = pkg_share_dir.find(marker);
      if (idx != std::string::npos) {
        fs::path ws_data_log = fs::path(pkg_share_dir.substr(0, idx)) / "data_log";
        if (fs::exists(ws_data_log, ec) || fs::exists(ws_data_log.parent_path(), ec)) {
          return ws_data_log.string();
        }
      }
    }

    auto check_env_ws = [&](const char* env_name) -> std::string {
      const char* ws = std::getenv(env_name);
      if (!ws || ws[0] == '\0') return "";
      fs::path p = fs::path(ws) / "data_log";
      if (fs::exists(p, ec)) return p.string();
      return "";
    };
    if (std::string p = check_env_ws("ROS_WORKSPACE"); !p.empty()) return p;
    if (std::string p = check_env_ws("ROS_WS"); !p.empty()) return p;

    fs::path ros2_ws_log(expandHomePath("~/ros2_ws/data_log"));
    if (fs::exists(ros2_ws_log, ec)) return ros2_ws_log.string();

    return "~/data_log";
  }

  /**
   * @brief Scan a data_log base directory for session subdirectories and their CSV log files
   * @param dir_raw Base directory path to scan (defaults to "~/data_log" if empty)
   * @return Vector of discovered data log sessions sorted newest-first
   */
  inline std::vector<data_log_session_t> scanDataLogs(const std::string& dir_raw) {
    namespace fs = std::filesystem;
    std::vector<data_log_session_t> out;

    fs::path base(expandHomePath(dir_raw.empty() ? "~/data_log" : dir_raw));
    std::error_code ec;
    if (!fs::exists(base, ec) || !fs::is_directory(base, ec)) {
      return out;
    }

    for (const auto& entry : fs::directory_iterator(base, ec)) {
      std::error_code item_ec;
      if (!entry.is_directory(item_ec)) continue;

      data_log_session_t sess;
      sess.name = entry.path().filename().string();
      if (!isSafeChildName(sess.name)) continue;
      sess.path = fs::weakly_canonical(entry.path(), item_ec).string();

      auto dir_lwt = fs::last_write_time(entry.path(), item_ec);
      if (!item_ec) {
        sess.modified_str = formatFileTime(dir_lwt, sess.mtime_epoch);
      }

      for (const auto& fentry : fs::directory_iterator(entry.path(), fs::directory_options::skip_permission_denied, item_ec)) {
        std::error_code f_ec;
        std::string fname = fentry.path().filename().string();
        if (fentry.is_regular_file(f_ec) && isSafeChildName(fname) && isCsvFilename(fname)) {
          data_log_file_t fi;
          fi.name       = fname;
          fi.size_bytes = fentry.file_size(f_ec);
          if (f_ec) fi.size_bytes = 0;

          auto flwt = fs::last_write_time(fentry.path(), f_ec);
          if (!f_ec) {
            fi.modified_str = formatFileTime(flwt, fi.mtime_epoch);
            if (fi.mtime_epoch > sess.mtime_epoch) {
              sess.mtime_epoch  = fi.mtime_epoch;
              sess.modified_str = fi.modified_str;
            }
          }
          sess.size_bytes += fi.size_bytes;
          sess.files.push_back(std::move(fi));
        } else {
          sess.other_entries++;
          if (fentry.is_regular_file(f_ec)) {
            uint64_t sz = fentry.file_size(f_ec);
            if (!f_ec) sess.size_bytes += sz;
          } else if (fentry.is_directory(f_ec)) {
            for (const auto& sub : fs::recursive_directory_iterator(fentry.path(), fs::directory_options::skip_permission_denied, f_ec)) {
              std::error_code sub_ec;
              if (sub.is_regular_file(sub_ec)) {
                uint64_t sz = sub.file_size(sub_ec);
                if (!sub_ec) sess.size_bytes += sz;
              }
            }
          }
        }
      }

      std::sort(sess.files.begin(), sess.files.end(),
                [](const data_log_file_t& a, const data_log_file_t& b) { return a.name < b.name; });
      out.push_back(std::move(sess));
    }

    std::sort(out.begin(), out.end(), [](const data_log_session_t& a, const data_log_session_t& b) {
      if (a.mtime_epoch != b.mtime_epoch) return a.mtime_epoch > b.mtime_epoch;
      return a.name > b.name;
    });
    return out;
  }

  /**
   * @brief Safely resolve and validate the canonical filesystem path of a CSV file inside a data_log session
   * @param base_dir_raw Base data_log directory path (defaults to "~/data_log" if empty)
   * @param session_name Direct child session directory name
   * @param file_name Direct child CSV filename inside the session directory
   * @param out_path Output canonical path to the validated CSV file
   * @param err_msg Output error message populated on failure
   * @return True if the CSV file exists and passes containment checks, false otherwise
   */
  inline bool resolveDataLogFilePath(const std::string& base_dir_raw, const std::string& session_name, const std::string& file_name,
                                     std::filesystem::path& out_path, std::string& err_msg) {
    namespace fs = std::filesystem;
    if (!isSafeChildName(session_name)) {
      err_msg = "Invalid session name: " + session_name;
      return false;
    }
    if (!isSafeChildName(file_name) || !isCsvFilename(file_name)) {
      err_msg = "Invalid CSV file name: " + file_name;
      return false;
    }

    std::error_code ec;
    fs::path base_canon = fs::weakly_canonical(fs::path(expandHomePath(base_dir_raw.empty() ? "~/data_log" : base_dir_raw)), ec);
    if (ec || !fs::exists(base_canon, ec) || !fs::is_directory(base_canon, ec)) {
      err_msg = "Data log directory does not exist: " + base_dir_raw;
      return false;
    }

    fs::path sess_canon = fs::weakly_canonical(base_canon / session_name, ec);
    if (ec || !fs::exists(sess_canon, ec) || !fs::is_directory(sess_canon, ec) || sess_canon.parent_path() != base_canon) {
      err_msg = "Data log session not found: " + session_name;
      return false;
    }

    fs::path file_canon = fs::weakly_canonical(sess_canon / file_name, ec);
    if (ec || !fs::exists(file_canon, ec) || !fs::is_regular_file(file_canon, ec) || file_canon.parent_path() != sess_canon) {
      err_msg = "CSV file not found: " + session_name + "/" + file_name;
      return false;
    }

    out_path = file_canon;
    return true;
  }

  /**
   * @brief Safely delete an entire data_log session directory after verifying containment
   * @param base_dir_raw Base data_log directory path (defaults to "~/data_log" if empty)
   * @param session_name Direct child session directory name to delete
   * @param freed_bytes Output count of bytes freed by deleting the session
   * @param err_msg Output error message populated on failure
   * @return True if the session directory was deleted, false otherwise
   */
  inline bool deleteDataLogSession(const std::string& base_dir_raw, const std::string& session_name, uint64_t& freed_bytes,
                                   std::string& err_msg) {
    namespace fs = std::filesystem;
    freed_bytes  = 0;

    if (!isSafeChildName(session_name)) {
      err_msg = "Invalid session name: " + session_name;
      return false;
    }

    std::error_code ec;
    fs::path base_canon = fs::weakly_canonical(fs::path(expandHomePath(base_dir_raw.empty() ? "~/data_log" : base_dir_raw)), ec);
    if (ec || !fs::exists(base_canon, ec) || !fs::is_directory(base_canon, ec)) {
      err_msg = "Data log directory does not exist: " + base_dir_raw;
      return false;
    }

    fs::path target = fs::weakly_canonical(base_canon / session_name, ec);
    if (ec || !fs::exists(target, ec) || !fs::is_directory(target, ec)) {
      err_msg = "Data log session not found: " + session_name;
      return false;
    }
    if (target.parent_path() != base_canon) {
      err_msg = "Refused to delete path outside data_log directory: " + session_name;
      return false;
    }

    for (const auto& sub : fs::recursive_directory_iterator(target, fs::directory_options::skip_permission_denied, ec)) {
      std::error_code f_ec;
      if (sub.is_regular_file(f_ec)) {
        uint64_t sz = sub.file_size(f_ec);
        if (!f_ec) freed_bytes += sz;
      }
    }

    fs::remove_all(target, ec);
    if (ec) {
      err_msg = "Failed to delete session '" + session_name + "': " + ec.message();
      return false;
    }
    return true;
  }

  /**
   * @brief Safely delete a single CSV file inside a data_log session and optionally prune an empty session folder
   * @param base_dir_raw Base data_log directory path (defaults to "~/data_log" if empty)
   * @param session_name Direct child session directory name
   * @param file_name Direct child CSV filename to delete
   * @param freed_bytes Output size in bytes of the deleted file
   * @param err_msg Output error message populated on failure
   * @param remove_empty_dir If true, remove the parent session directory when it becomes empty
   * @param out_dir_removed Optional output flag set to true if the parent session directory was also removed
   * @return True if the file was deleted successfully, false otherwise
   */
  inline bool deleteDataLogFile(const std::string& base_dir_raw, const std::string& session_name, const std::string& file_name,
                                uint64_t& freed_bytes, std::string& err_msg, bool remove_empty_dir = false, bool* out_dir_removed = nullptr) {
    namespace fs = std::filesystem;
    freed_bytes  = 0;
    if (out_dir_removed) *out_dir_removed = false;

    fs::path target;
    if (!resolveDataLogFilePath(base_dir_raw, session_name, file_name, target, err_msg)) {
      return false;
    }

    std::error_code ec;
    uint64_t sz = fs::file_size(target, ec);
    if (!ec) freed_bytes = sz;

    fs::path parent_dir = target.parent_path();
    fs::remove(target, ec);
    if (ec) {
      err_msg = "Failed to delete file '" + session_name + "/" + file_name + "': " + ec.message();
      return false;
    }

    if (remove_empty_dir && !parent_dir.empty()) {
      std::error_code emp_ec;
      if (fs::is_empty(parent_dir, emp_ec) && !emp_ec) {
        fs::remove(parent_dir, emp_ec);
        if (!emp_ec && out_dir_removed) {
          *out_dir_removed = true;
        }
      }
    }
    return true;
  }

  // =========================================================================
  // YAML Parameter Config Scanner, Parser & Comment-Preserving In-Place Updater
  // =========================================================================
  struct config_file_info_t {
    std::string rel_path;
    std::string full_path;
  };

  struct yaml_param_item_t {
    size_t line_index = 0;
    std::string full_key;
    std::string display_key;
    std::string value;      // unquoted value for editing
    std::string raw_value;  // original token as written in YAML
    std::string value_type; // "bool" | "int" | "float" | "array" | "string"
    bool was_quoted = false;
    char quote_char = '"';
    std::string comment;
  };

  /**
   * @brief Check case-insensitively whether a filename ends with ".yaml" or ".yml"
   * @param name Filename to inspect
   * @return True if the filename has a YAML extension, false otherwise
   */
  inline bool isYamlFilename(const std::string& name) {
    std::string lower = name;
    for (char& c : lower) {
      if (c >= 'A' && c <= 'Z') c = static_cast<char>(c - 'A' + 'a');
    }
    auto ends_with = [&](const std::string& suffix) {
      return lower.size() > suffix.size() && lower.compare(lower.size() - suffix.size(), suffix.size(), suffix) == 0;
    };
    return ends_with(".yaml") || ends_with(".yml");
  }

  /**
   * @brief Return a copy of a string with leading and trailing ASCII whitespace removed
   * @param s Input string to trim
   * @return Trimmed string copy
   */
  inline std::string trimCopy(const std::string& s) {
    size_t b = 0;
    while (b < s.size() && (s[b] == ' ' || s[b] == '\t' || s[b] == '\r' || s[b] == '\n')) ++b;
    size_t e = s.size();
    while (e > b && (s[e - 1] == ' ' || s[e - 1] == '\t' || s[e - 1] == '\r' || s[e - 1] == '\n')) --e;
    return s.substr(b, e - b);
  }

  /**
   * @brief Recursively scan configuration directories (including symlink-install sources) for YAML parameter files
   * @param search_dirs List of directories to scan for YAML config files
   * @return Sorted vector of discovered YAML configuration file descriptors, deduplicated by relative path
   */
  inline std::vector<config_file_info_t> scanConfigFiles(const std::vector<std::string>& search_dirs) {
    namespace fs         = std::filesystem;
    const auto iter_opts = fs::directory_options::skip_permission_denied | fs::directory_options::follow_directory_symlink;
    constexpr int kMaxScanDepth = 6;
    std::vector<fs::path> dirs_to_scan;

    auto push_unique_dir = [&](const fs::path& dir_path) {
      std::error_code ec;
      if (dir_path.empty() || dir_path == dir_path.root_path()) return;
      if (!fs::exists(dir_path, ec) || !fs::is_directory(dir_path, ec)) return;
      fs::path norm = dir_path.lexically_normal();
      if (norm.string().size() > 1 && norm.string().back() == '/') {
        norm = norm.parent_path();
      }
      for (const auto& existing : dirs_to_scan) {
        if (existing == norm) return;
      }
      dirs_to_scan.push_back(norm);
    };

    for (const auto& d : search_dirs) {
      if (d.empty()) continue;
      fs::path p(expandHomePath(d));
      p = p.lexically_normal();
      if (p.string().size() > 1 && p.string().back() == '/') {
        p = p.parent_path();
      }
      std::error_code ec;
      if (!fs::exists(p, ec) || !fs::is_directory(p, ec)) continue;

      // If p itself is a symlink (e.g., symlink-install), resolve to the real source directory first
      fs::path canon_p = fs::canonical(p, ec);
      if (!ec && canon_p != p) {
        push_unique_dir(canon_p);
      }

      // Discover symlink-install source config directory from child symlinks so edits persist in src/
      std::error_code it_ec;
      for (fs::recursive_directory_iterator it(p, iter_opts, it_ec), end; !it_ec && it != end; it.increment(it_ec)) {
        if (it.depth() >= 4) {
          it.disable_recursion_pending();
        }
        std::error_code sym_ec;
        if (fs::is_symlink(it->symlink_status(sym_ec))) {
          fs::path target = fs::read_symlink(it->path(), sym_ec);
          if (!sym_ec) {
            if (target.is_relative()) {
              target = (it->path().parent_path() / target).lexically_normal();
            }
            // Use lexically_relative (NOT fs::relative, which dereferences symlinks and can climb to '/')
            fs::path rel = it->path().lexically_relative(p);
            if (!rel.empty() && rel.begin()->string() != ".." && rel.begin()->string() != ".") {
              fs::path src_cfg = target;
              size_t depth     = 0;
              for (auto rit = rel.begin(); rit != rel.end(); ++rit) ++depth;
              for (size_t i = 0; i < depth; ++i) {
                src_cfg = src_cfg.parent_path();
              }
              if (!src_cfg.empty() && src_cfg != src_cfg.root_path() && fs::exists(src_cfg, sym_ec) && fs::is_directory(src_cfg, sym_ec)) {
                push_unique_dir(src_cfg);
                break;
              }
            }
          }
        }
      }
      push_unique_dir(p);
    }

    std::vector<config_file_info_t> results;
    std::set<std::string> seen_rel;
    std::set<std::string> visited_roots;

    for (const auto& root : dirs_to_scan) {
      std::error_code ec;
      if (!fs::exists(root, ec) || !fs::is_directory(root, ec)) continue;
      std::string root_key = fs::weakly_canonical(root, ec).string();
      if (!root_key.empty() && !visited_roots.insert(root_key).second) continue;

      std::error_code it_ec;
      for (fs::recursive_directory_iterator it(root, iter_opts, it_ec), end; !it_ec && it != end; it.increment(it_ec)) {
        if (it.depth() >= kMaxScanDepth) {
          it.disable_recursion_pending();
        }
        std::error_code item_ec;
        if (!it->is_regular_file(item_ec)) continue;
        std::string fname = it->path().filename().string();
        if (!isYamlFilename(fname)) continue;
        // Use lexically_relative so symlinked files keep their logical path under root
        fs::path rel_p = it->path().lexically_relative(root);
        if (rel_p.empty() || rel_p.begin()->string() == "..") continue;
        std::string rel_str = rel_p.generic_string();
        if (seen_rel.insert(rel_str).second) {
          results.push_back({rel_str, fs::weakly_canonical(it->path(), item_ec).string()});
        }
      }
    }

    std::sort(results.begin(), results.end(), [](const config_file_info_t& a, const config_file_info_t& b) { return a.rel_path < b.rel_path; });
    return results;
  }

  /**
   * @brief Infer a simple YAML scalar/array type label ("bool", "int", "float", "array", or "string")
   * @param raw Raw trimmed YAML value token
   * @param was_quoted True if the token was wrapped in single or double quotes
   * @return Inferred type name string
   */
  inline std::string inferYamlValueType(const std::string& raw, bool was_quoted) {
    if (was_quoted) return "string";
    if (raw == "true" || raw == "false" || raw == "True" || raw == "False") return "bool";
    if (raw.size() >= 2 && raw.front() == '[' && raw.back() == ']') return "array";

    char* end_int = nullptr;
    std::strtoll(raw.c_str(), &end_int, 10);
    if (end_int != raw.c_str() && *end_int == '\0') return "int";

    char* end_dbl = nullptr;
    std::strtod(raw.c_str(), &end_dbl);
    if (end_dbl != raw.c_str() && *end_dbl == '\0') return "float";

    return "string";
  }

  /**
   * @brief Split the right-hand side of a YAML key-value line into its value token and inline comment
   * @param rhs Substring following the ':' delimiter on a YAML line
   * @param out_val Output trimmed value token before any unquoted inline '#' comment
   * @param out_comment Output trimmed inline comment text without the leading '#'
   */
  inline void splitYamlValueAndComment(const std::string& rhs, std::string& out_val, std::string& out_comment) {
    out_val.clear();
    out_comment.clear();
    bool in_single = false;
    bool in_double = false;
    int bracket    = 0;

    size_t comment_pos = std::string::npos;
    for (size_t i = 0; i < rhs.size(); ++i) {
      char c = rhs[i];
      if (c == '\'' && !in_double) {
        in_single = !in_single;
      } else if (c == '"' && !in_single) {
        if (i == 0 || rhs[i - 1] != '\\') in_double = !in_double;
      } else if (!in_single && !in_double) {
        if (c == '[')
          ++bracket;
        else if (c == ']' && bracket > 0)
          --bracket;
        else if (c == '#' && bracket == 0 && (i == 0 || rhs[i - 1] == ' ' || rhs[i - 1] == '\t')) {
          comment_pos = i;
          break;
        }
      }
    }

    if (comment_pos != std::string::npos) {
      out_val     = trimCopy(rhs.substr(0, comment_pos));
      out_comment = trimCopy(rhs.substr(comment_pos + 1));
    } else {
      out_val = trimCopy(rhs);
    }
  }

  /**
   * @brief Parse leaf key-value parameters from a ROS 2 YAML configuration file while capturing line metadata
   * @param file_path Path to the YAML file to parse
   * @param raw_content_out Output string populated with the normalized raw file contents
   * @return Vector of parsed YAML parameter items with full/display keys, types, and inline comments
   */
  inline std::vector<yaml_param_item_t> parseYamlParameters(const std::string& file_path, std::string& raw_content_out) {
    std::vector<yaml_param_item_t> items;
    raw_content_out.clear();

    std::ifstream ifs(file_path);
    if (!ifs) return items;

    std::ostringstream raw_ss;
    std::vector<std::string> lines;
    std::string line;
    while (std::getline(ifs, line)) {
      if (!line.empty() && line.back() == '\r') line.pop_back();
      lines.push_back(line);
      raw_ss << line << "\n";
    }
    raw_content_out = raw_ss.str();

    std::vector<std::pair<int, std::string>> stack;
    for (size_t idx = 0; idx < lines.size(); ++idx) {
      const std::string& ln = lines[idx];
      size_t first_non_ws   = ln.find_first_not_of(" \t");
      if (first_non_ws == std::string::npos) continue;
      if (ln[first_non_ws] == '#' || ln[first_non_ws] == '-') continue;

      int indent = static_cast<int>(first_non_ws);
      while (!stack.empty() && stack.back().first >= indent) {
        stack.pop_back();
      }

      // Find ':' outside quotes
      size_t colon_pos = std::string::npos;
      bool in_s = false, in_d = false;
      for (size_t i = first_non_ws; i < ln.size(); ++i) {
        char c = ln[i];
        if (c == '\'' && !in_d)
          in_s = !in_s;
        else if (c == '"' && !in_s)
          in_d = !in_d;
        else if (c == ':' && !in_s && !in_d && (i + 1 == ln.size() || ln[i + 1] == ' ' || ln[i + 1] == '\t')) {
          colon_pos = i;
          break;
        }
      }
      if (colon_pos == std::string::npos) continue;

      std::string key = trimCopy(ln.substr(first_non_ws, colon_pos - first_non_ws));
      if (key.empty()) continue;

      std::string rhs = (colon_pos + 1 < ln.size()) ? ln.substr(colon_pos + 1) : "";
      std::string val_token, comment;
      splitYamlValueAndComment(rhs, val_token, comment);

      if (val_token.empty()) {
        stack.emplace_back(indent, key);
        continue;
      }

      std::string full_key;
      for (const auto& kv : stack) {
        if (!full_key.empty()) full_key += ".";
        full_key += kv.second;
      }
      if (!full_key.empty()) full_key += ".";
      full_key += key;

      // Strip leading "<node>.ros__parameters." for compact display
      std::string display_key = full_key;
      const std::string rp    = "ros__parameters.";
      size_t rp_pos           = display_key.find(rp);
      if (rp_pos != std::string::npos) {
        display_key = display_key.substr(rp_pos + rp.size());
      }

      yaml_param_item_t item;
      item.line_index  = idx;
      item.full_key    = full_key;
      item.display_key = display_key;
      item.raw_value   = val_token;
      item.comment     = comment;

      if (val_token.size() >= 2 && ((val_token.front() == '"' && val_token.back() == '"') ||
                                    (val_token.front() == '\'' && val_token.back() == '\''))) {
        item.was_quoted = true;
        item.quote_char = val_token.front();
        item.value      = val_token.substr(1, val_token.size() - 2);
      } else {
        item.was_quoted = false;
        item.value      = val_token;
      }
      item.value_type = inferYamlValueType(val_token, item.was_quoted);
      items.push_back(std::move(item));
    }

    return items;
  }

  /**
   * @brief Update specified YAML parameter values in place while preserving indentation, quoting, and comments
   * @param file_path Path to the YAML file to modify
   * @param updates Vector of (key, new_value) pairs matching either full_key or display_key
   * @param updated_count Output count of lines whose content actually changed
   * @param err_msg Output error message populated on read/write failure
   * @return True if the file was updated and written successfully, false otherwise
   */
  inline bool updateYamlParametersInPlace(const std::string& file_path,
                                          const std::vector<std::pair<std::string, std::string>>& updates,
                                          size_t& updated_count, std::string& err_msg) {
    updated_count = 0;
    std::string raw;
    auto items = parseYamlParameters(file_path, raw);
    if (raw.empty() && items.empty()) {
      err_msg = "Failed to read YAML file: " + file_path;
      return false;
    }

    std::vector<std::string> lines;
    {
      std::istringstream iss(raw);
      std::string ln;
      while (std::getline(iss, ln)) {
        lines.push_back(ln);
      }
    }

    for (const auto& upd : updates) {
      const std::string& target_key = upd.first;
      const std::string& new_val    = upd.second;

      const yaml_param_item_t* matched = nullptr;
      for (const auto& it : items) {
        if (it.full_key == target_key || it.display_key == target_key) {
          matched = &it;
          break;
        }
      }
      if (!matched || matched->line_index >= lines.size()) continue;

      const std::string& orig = lines[matched->line_index];
      size_t first_non_ws     = orig.find_first_not_of(" \t");
      size_t colon_pos        = orig.find(':', first_non_ws);
      if (colon_pos == std::string::npos) continue;

      std::string formatted_val = trimCopy(new_val);
      if (matched->was_quoted) {
        char q = matched->quote_char;
        if (!(formatted_val.size() >= 2 && formatted_val.front() == q && formatted_val.back() == q)) {
          formatted_val = std::string(1, q) + formatted_val + std::string(1, q);
        }
      } else if (matched->value_type == "string" &&
                 (formatted_val.empty() || formatted_val.find(' ') != std::string::npos || formatted_val.find('#') != std::string::npos)) {
        formatted_val = "\"" + formatted_val + "\"";
      }

      std::string prefix   = orig.substr(0, colon_pos + 1);
      std::string new_line = prefix + " " + formatted_val;
      if (!matched->comment.empty()) {
        new_line += " # " + matched->comment;
      }

      if (lines[matched->line_index] != new_line) {
        lines[matched->line_index] = new_line;
        updated_count++;
      }
    }

    std::ofstream ofs(file_path, std::ios::trunc);
    if (!ofs) {
      err_msg = "Failed to write YAML file (permission denied?): " + file_path;
      return false;
    }
    for (size_t i = 0; i < lines.size(); ++i) {
      ofs << lines[i] << "\n";
    }
    return true;
  }

} // namespace mpc_navigation
