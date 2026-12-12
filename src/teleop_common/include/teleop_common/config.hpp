// teleop_common/config.hpp —— 极简 key = value 配置文件 + 命令行 --key=value 覆盖
//
// 文件格式：
//   # 注释
//   remote_ip = 127.0.0.1
//   axis_map  = -1 0 0  0 -1 0  0 0 1
#pragma once

#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace teleop {

class Config {
 public:
  void loadFile(const std::string& path) {
    std::ifstream f(path);
    if (!f) throw std::runtime_error("cannot open config file: " + path);
    std::string line;
    int ln = 0;
    while (std::getline(f, line)) {
      ++ln;
      auto hash = line.find('#');
      if (hash != std::string::npos) line = line.substr(0, hash);
      auto eq = line.find('=');
      if (eq == std::string::npos) {
        if (trim(line).empty()) continue;
        throw std::runtime_error(path + ":" + std::to_string(ln) + ": expected key = value");
      }
      kv_[trim(line.substr(0, eq))] = trim(line.substr(eq + 1));
    }
  }

  // 解析 argv：--config=file 先加载，其余 --key=value 覆盖
  void parseArgs(int argc, char** argv) {
    std::vector<std::pair<std::string, std::string>> overrides;
    for (int i = 1; i < argc; ++i) {
      std::string a = argv[i];
      if (a.rfind("--", 0) != 0) throw std::runtime_error("unknown argument: " + a);
      a = a.substr(2);
      auto eq = a.find('=');
      std::string k = eq == std::string::npos ? a : a.substr(0, eq);
      std::string v = eq == std::string::npos ? "1" : a.substr(eq + 1);
      if (k == "config") loadFile(v);
      else overrides.emplace_back(k, v);
    }
    for (auto& kv : overrides) kv_[kv.first] = kv.second;
  }

  bool has(const std::string& k) const { return kv_.count(k) > 0; }
  void set(const std::string& k, const std::string& v) { kv_[k] = v; }

  std::string getString(const std::string& k, const std::string& def) const {
    auto it = kv_.find(k);
    return it == kv_.end() ? def : it->second;
  }
  double getDouble(const std::string& k, double def) const {
    auto it = kv_.find(k);
    return it == kv_.end() ? def : std::stod(it->second);
  }
  int getInt(const std::string& k, int def) const {
    auto it = kv_.find(k);
    return it == kv_.end() ? def : std::stoi(it->second);
  }
  bool getBool(const std::string& k, bool def) const {
    auto it = kv_.find(k);
    if (it == kv_.end()) return def;
    const std::string& v = it->second;
    return v == "1" || v == "true" || v == "yes" || v == "on";
  }
  std::vector<double> getVector(const std::string& k, const std::vector<double>& def) const {
    auto it = kv_.find(k);
    if (it == kv_.end()) return def;
    std::vector<double> out;
    std::string s = it->second;
    for (char& c : s)
      if (c == ',' || c == '[' || c == ']') c = ' ';
    std::istringstream is(s);
    double d;
    while (is >> d) out.push_back(d);
    return out;
  }

  std::string dump() const {
    std::ostringstream os;
    for (auto& kv : kv_) os << "  " << kv.first << " = " << kv.second << "\n";
    return os.str();
  }

 private:
  static std::string trim(const std::string& s) {
    auto b = s.find_first_not_of(" \t\r\n");
    if (b == std::string::npos) return "";
    auto e = s.find_last_not_of(" \t\r\n");
    return s.substr(b, e - b + 1);
  }
  std::map<std::string, std::string> kv_;
};

}  // namespace teleop
