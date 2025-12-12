#pragma once

#include <fstream>
#include <string>
#include <array>
#include <cstddef>

namespace controller {

template<std::size_t N>
class CsvSaver {
 public:
  explicit CsvSaver(const std::string& file_path = "/home/root/data.csv") {
      file_.open(file_path);
      is_open_ = file_.is_open();
  }
  
  ~CsvSaver() {
      if (file_.is_open()) {
          file_.close();
      }
  }
  
  void writeHeaders(const std::array<std::string, N>& headers) {
      if (!is_open_) return;
      for (std::size_t i = 0; i < N; ++i) {
          file_ << headers[i];
          if (i != N - 1) file_ << ",";
      }
      file_ << "\n";
  }

  void writeRow(const std::array<double, N>& data) {
      if (!is_open_) return;
      for (std::size_t i = 0; i < N; ++i) {
          file_ << data[i];
          if (i != N - 1) file_ << ",";
      }
      file_ << "\n";
  }

  void flush() {
      if (is_open_) file_.flush();
  }

 private:
  std::ofstream file_;
  bool is_open_;
};

}  // namespace controller