#pragma once

#include <cerrno>
#include <cstdio>
#include <fcntl.h>
#include <memory>
#include <ostream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <unistd.h>

namespace eskf_localizer {

// Keep the descriptor returned by O_EXCL for the entire run. Reopening by
// path would let a concurrent rename redirect writes to a different file.
class TraceFile final : public std::ostream
{
public:
  TraceFile() : std::ostream(nullptr)
  {
    rdbuf(&buffer_);
  }

  ~TraceFile() override
  {
    close();
  }

  void open(const std::string& path)
  {
    if (is_open() || path.find('\0') != std::string::npos) {
      throw std::invalid_argument("invalid or repeated trace open");
    }
    buffer_.open(path);
  }

  bool is_open() const
  {
    return buffer_.fd >= 0;
  }

  // Startup only. During estimation, drain only when the buffer fills.
  void checkHeader()
  {
    if (is_open() && !flush()) {
      throw std::runtime_error("cannot write trace header: " + buffer_.path);
    }
  }

  bool close() noexcept
  {
    if (is_open()) {
      if (buffer_.pubsync() != 0) {
        buffer_.failed = true;
      }
      if (::close(buffer_.fd) != 0) {
        buffer_.report("close", errno);
      }
      buffer_.fd = -1;
      if (!good() && !buffer_.failed) {
        buffer_.report("format", EIO);
      }
    }
    return !buffer_.failed;
  }

private:
  struct Buffer final : std::streambuf
  {
    int fd = -1;
    bool failed = false;
    std::string path;
    std::unique_ptr<char[]> data;

    void open(const std::string& name)
    {
      path = name;
      constexpr int capacity = 16384;
      data = std::make_unique<char[]>(capacity);
      fd = ::open(path.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0600);
      if (fd < 0) {
        throw std::system_error(errno, std::generic_category(), path);
      }
      setp(data.get(), data.get() + capacity);
    }

    void report(const char* operation, int error) noexcept
    {
      if (!failed) {
        std::fprintf(stderr, "Trace %s failed for %s (errno %d)\n", operation, path.c_str(), error);
        failed = true;
      }
    }

    int sync() override
    {
      if (failed || fd < 0) {
        return -1;
      }
      for (auto* pos = pbase(); pos < pptr();) {
        const auto n = ::write(fd, pos, pptr() - pos);
        if (n < 0 && errno == EINTR) {
          continue;
        }
        if (n <= 0) {
          report("write", n < 0 ? errno : EIO);
          return -1;
        }
        pos += n;
      }
      setp(pbase(), epptr());
      return 0;
    }

    int_type overflow(int_type ch) override
    {
      if (sync() != 0) {
        return traits_type::eof();
      }
      if (!traits_type::eq_int_type(ch, traits_type::eof())) {
        sputc(traits_type::to_char_type(ch));
      }
      return traits_type::not_eof(ch);
    }
  } buffer_;
};

} // namespace eskf_localizer
