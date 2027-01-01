#pragma once

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <vector>

namespace mpc_navigation {

  struct MiniJsonValue {
    enum class Type { Null, Bool, Number, String, Array, Object };
    Type type = Type::Null;
    bool bool_val = false;
    double num_val = 0.0;
    std::string str_val;
    std::vector<MiniJsonValue> arr_val;
    std::map<std::string, MiniJsonValue> obj_val;

    const MiniJsonValue* find(const std::string& key) const {
      if (type != Type::Object) return nullptr;
      auto it = obj_val.find(key);
      return (it == obj_val.end()) ? nullptr : &it->second;
    }

    std::string getString(const std::string& key, const std::string& def = "") const {
      const auto* v = find(key);
      return (v && v->type == Type::String) ? v->str_val : def;
    }

    bool getBool(const std::string& key, bool def = false) const {
      const auto* v = find(key);
      return (v && v->type == Type::Bool) ? v->bool_val : def;
    }

    std::vector<std::string> getStringArray(const std::string& key) const {
      std::vector<std::string> out;
      const auto* v = find(key);
      if (!v || v->type != Type::Array) return out;
      for (const auto& item : v->arr_val) {
        if (item.type == Type::String && !item.str_val.empty()) {
          out.push_back(item.str_val);
        }
      }
      return out;
    }
  };

  class MiniJsonParser {
  public:
    explicit MiniJsonParser(const std::string& s) : s_(s) {}

    bool parse(MiniJsonValue& out, std::string& err) {
      skipWs();
      if (!parseValue(out, err)) return false;
      skipWs();
      if (pos_ != s_.size()) {
        err = "Unexpected trailing characters at offset " + std::to_string(pos_);
        return false;
      }
      return true;
    }

  private:
    const std::string& s_;
    size_t pos_ = 0;

    void skipWs() {
      while (pos_ < s_.size() && std::isspace(static_cast<unsigned char>(s_[pos_]))) ++pos_;
    }

    bool parseValue(MiniJsonValue& out, std::string& err) {
      skipWs();
      if (pos_ >= s_.size()) {
        err = "Unexpected end of JSON";
        return false;
      }
      char c = s_[pos_];
      if (c == '{') return parseObject(out, err);
      if (c == '[') return parseArray(out, err);
      if (c == '"') {
        out.type = MiniJsonValue::Type::String;
        return parseString(out.str_val, err);
      }
      if (c == 't' && s_.compare(pos_, 4, "true") == 0) {
        pos_ += 4;
        out.type = MiniJsonValue::Type::Bool;
        out.bool_val = true;
        return true;
      }
      if (c == 'f' && s_.compare(pos_, 5, "false") == 0) {
        pos_ += 5;
        out.type = MiniJsonValue::Type::Bool;
        out.bool_val = false;
        return true;
      }
      if (c == 'n' && s_.compare(pos_, 4, "null") == 0) {
        pos_ += 4;
        out.type = MiniJsonValue::Type::Null;
        return true;
      }
      if (c == '-' || std::isdigit(static_cast<unsigned char>(c))) {
        return parseNumber(out, err);
      }
      err = std::string("Unexpected character '") + c + "' at offset " + std::to_string(pos_);
      return false;
    }

    bool parseString(std::string& out, std::string& err) {
      if (pos_ >= s_.size() || s_[pos_] != '"') {
        err = "Expected '\"' at offset " + std::to_string(pos_);
        return false;
      }
      ++pos_;
      out.clear();
      while (pos_ < s_.size()) {
        char c = s_[pos_++];
        if (c == '"') return true;
        if (c == '\\') {
          if (pos_ >= s_.size()) {
            err = "Unterminated escape sequence";
            return false;
          }
          char esc = s_[pos_++];
          switch (esc) {
            case '"': out.push_back('"'); break;
            case '\\': out.push_back('\\'); break;
            case '/': out.push_back('/'); break;
            case 'b': out.push_back('\b'); break;
            case 'f': out.push_back('\f'); break;
            case 'n': out.push_back('\n'); break;
            case 'r': out.push_back('\r'); break;
            case 't': out.push_back('\t'); break;
            case 'u': {
              if (pos_ + 4 > s_.size()) {
                err = "Incomplete \\u escape";
                return false;
              }
              unsigned int cp = 0;
              for (int i = 0; i < 4; ++i) {
                char h = s_[pos_++];
                cp <<= 4;
                if (h >= '0' && h <= '9') cp |= static_cast<unsigned int>(h - '0');
                else if (h >= 'a' && h <= 'f') cp |= static_cast<unsigned int>(h - 'a' + 10);
                else if (h >= 'A' && h <= 'F') cp |= static_cast<unsigned int>(h - 'A' + 10);
                else {
                  err = "Invalid hex digit in \\u escape";
                  return false;
                }
              }
              if (cp <= 0x7F) {
                out.push_back(static_cast<char>(cp));
              } else if (cp <= 0x7FF) {
                out.push_back(static_cast<char>(0xC0 | ((cp >> 6) & 0x1F)));
                out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
              } else {
                out.push_back(static_cast<char>(0xE0 | ((cp >> 12) & 0x0F)));
                out.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
                out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
              }
              break;
            }
            default:
              out.push_back(esc);
              break;
          }
        } else {
          out.push_back(c);
        }
      }
      err = "Unterminated JSON string";
      return false;
    }

    bool parseNumber(MiniJsonValue& out, std::string& err) {
      const char* start = s_.c_str() + pos_;
      char* end_ptr = nullptr;
      double v = std::strtod(start, &end_ptr);
      if (end_ptr == start) {
        err = "Invalid JSON number at offset " + std::to_string(pos_);
        return false;
      }
      pos_ = static_cast<size_t>(end_ptr - s_.c_str());
      out.type = MiniJsonValue::Type::Number;
      out.num_val = v;
      return true;
    }

    bool parseArray(MiniJsonValue& out, std::string& err) {
      ++pos_; // skip '['
      out.type = MiniJsonValue::Type::Array;
      out.arr_val.clear();
      skipWs();
      if (pos_ < s_.size() && s_[pos_] == ']') {
        ++pos_;
        return true;
      }
      while (pos_ < s_.size()) {
        MiniJsonValue item;
        if (!parseValue(item, err)) return false;
        out.arr_val.push_back(std::move(item));
        skipWs();
        if (pos_ < s_.size() && s_[pos_] == ',') {
          ++pos_;
          continue;
        }
        if (pos_ < s_.size() && s_[pos_] == ']') {
          ++pos_;
          return true;
        }
        err = "Expected ',' or ']' in array at offset " + std::to_string(pos_);
        return false;
      }
      err = "Unterminated array";
      return false;
    }

    bool parseObject(MiniJsonValue& out, std::string& err) {
      ++pos_; // skip '{'
      out.type = MiniJsonValue::Type::Object;
      out.obj_val.clear();
      skipWs();
      if (pos_ < s_.size() && s_[pos_] == '}') {
        ++pos_;
        return true;
      }
      while (pos_ < s_.size()) {
        skipWs();
        std::string key;
        if (!parseString(key, err)) return false;
        skipWs();
        if (pos_ >= s_.size() || s_[pos_] != ':') {
          err = "Expected ':' after object key at offset " + std::to_string(pos_);
          return false;
        }
        ++pos_;
        MiniJsonValue val;
        if (!parseValue(val, err)) return false;
        out.obj_val[std::move(key)] = std::move(val);
        skipWs();
        if (pos_ < s_.size() && s_[pos_] == ',') {
          ++pos_;
          continue;
        }
        if (pos_ < s_.size() && s_[pos_] == '}') {
          ++pos_;
          return true;
        }
        err = "Expected ',' or '}' in object at offset " + std::to_string(pos_);
        return false;
      }
      err = "Unterminated object";
      return false;
    }
  };

  struct plugin_action_spec_t {
    std::string id;
    std::string label;
    std::string service;
    std::string style = "default";
  };

  struct plugin_spec_t {
    std::string id;
    std::string name;
    std::string description;
    bool enabled = true;
    std::vector<std::string> viewers;
    std::string ui_type = "generic";
    bool default_visible = true;

    std::vector<std::string> detect_nodes;
    std::string detect_service;
    std::string status_topic;
    std::string info_topic;
    std::string image_compressed_topic;
    std::vector<plugin_action_spec_t> actions;
  };

  inline std::vector<plugin_spec_t> makeDefaultPluginSpecs(const std::string& viewer_id) {
    std::vector<plugin_spec_t> specs;

    // 1. slam_explorer
    {
      plugin_spec_t p;
      p.id = "slam_explorer";
      p.name = "自動探索 (Auto Explorer)";
      p.description = "フロンティア探索による自動マッピングプラグイン";
      p.enabled = true;
      p.viewers = {"simple_slam", "mpc_navigation"};
      p.ui_type = "explorer";
      p.default_visible = true;
      p.detect_nodes = {"frontier_explorer"};
      p.detect_service = "/slam_explorer/start";
      p.status_topic = "/slam_explorer/status";
      p.actions = {
          {"start", "探索開始", "/slam_explorer/start", "primary"},
          {"stop", "探索停止", "/slam_explorer/stop", "danger"},
          {"pause", "一時停止", "/slam_explorer/pause", "default"},
          {"return_home", "帰還", "/slam_explorer/return_home", "default"},
      };
      if (viewer_id.empty() || std::find(p.viewers.begin(), p.viewers.end(), viewer_id) != p.viewers.end()) {
        specs.push_back(std::move(p));
      }
    }

    // 2. person_follower
    {
      plugin_spec_t p;
      p.id = "person_follower";
      p.name = "人追従 (Person Follower)";
      p.description = "単眼カメラ人物検出・トラッキング + ローカルMPC障害物回避追従";
      p.enabled = false;
      p.viewers = {"mpc_navigation"};
      p.ui_type = "person_follower";
      p.default_visible = true;
      p.detect_nodes = {"person_follower_node"};
      p.detect_service = "/person_follower/start";
      p.status_topic = "/person_follower/status";
      p.info_topic = "/person_follower/info";
      p.image_compressed_topic = "/person_follower/debug_image/compressed";
      p.actions = {
          {"start", "追従開始", "/person_follower/start", "primary"},
          {"stop", "追従停止", "/person_follower/stop", "danger"},
          {"relock", "再ロック", "/person_follower/relock", "default"},
      };
      if (viewer_id.empty() || std::find(p.viewers.begin(), p.viewers.end(), viewer_id) != p.viewers.end()) {
        specs.push_back(std::move(p));
      }
    }

    return specs;
  }

  inline bool parsePluginsManifestJson(const std::string& raw_json, const std::string& viewer_id,
                                       std::vector<plugin_spec_t>& out_specs, std::string& err) {
    MiniJsonValue root;
    MiniJsonParser parser(raw_json);
    if (!parser.parse(root, err)) return false;
    if (root.type != MiniJsonValue::Type::Object) {
      err = "Root JSON value must be an object.";
      return false;
    }
    const auto* arr = root.find("plugins");
    if (!arr || arr->type != MiniJsonValue::Type::Array) {
      err = "JSON must contain a 'plugins' array.";
      return false;
    }

    std::set<std::string> seen_ids;
    std::vector<plugin_spec_t> parsed;
    for (size_t i = 0; i < arr->arr_val.size(); ++i) {
      const auto& item = arr->arr_val[i];
      if (item.type != MiniJsonValue::Type::Object) {
        err = "plugins[" + std::to_string(i) + "] must be an object.";
        return false;
      }
      plugin_spec_t spec;
      spec.id = item.getString("id");
      if (spec.id.empty()) {
        err = "plugins[" + std::to_string(i) + "] is missing a non-empty 'id'.";
        return false;
      }
      for (char ch : spec.id) {
        if (!std::isalnum(static_cast<unsigned char>(ch)) && ch != '_' && ch != '-') {
          err = "Plugin id '" + spec.id + "' contains invalid characters (allowed: a-z, A-Z, 0-9, _, -).";
          return false;
        }
      }
      if (!seen_ids.insert(spec.id).second) {
        err = "Duplicate plugin id '" + spec.id + "'.";
        return false;
      }
      spec.name = item.getString("name", spec.id);
      spec.description = item.getString("description", "");
      spec.enabled = item.getBool("enabled", true);
      spec.viewers = item.getStringArray("viewers");

      if (const auto* ui = item.find("ui"); ui && ui->type == MiniJsonValue::Type::Object) {
        spec.ui_type = ui->getString("type", "generic");
        spec.default_visible = ui->getBool("default_visible", true);
      }
      if (const auto* ros = item.find("ros"); ros && ros->type == MiniJsonValue::Type::Object) {
        spec.detect_nodes = ros->getStringArray("detect_nodes");
        spec.detect_service = ros->getString("detect_service", "");
        spec.status_topic = ros->getString("status_topic", "");
        spec.info_topic = ros->getString("info_topic", "");
        spec.image_compressed_topic = ros->getString("image_compressed_topic", "");
        if (const auto* acts = ros->find("actions"); acts && acts->type == MiniJsonValue::Type::Array) {
          for (const auto& a : acts->arr_val) {
            if (a.type != MiniJsonValue::Type::Object) continue;
            plugin_action_spec_t act;
            act.id = a.getString("id");
            act.label = a.getString("label", act.id);
            act.service = a.getString("service");
            act.style = a.getString("style", "default");
            if (!act.id.empty() && !act.service.empty()) {
              spec.actions.push_back(std::move(act));
            }
          }
        }
      }

      if (viewer_id.empty() || spec.viewers.empty() ||
          std::find(spec.viewers.begin(), spec.viewers.end(), viewer_id) != spec.viewers.end()) {
        parsed.push_back(std::move(spec));
      }
    }

    out_specs = std::move(parsed);
    return true;
  }

  inline bool loadPluginsManifestFile(const std::string& path, const std::string& viewer_id,
                                      std::vector<plugin_spec_t>& out_specs, std::string& raw_out, std::string& err) {
    if (path.empty()) {
      err = "Plugins config path is empty.";
      return false;
    }
    std::ifstream ifs(path);
    if (!ifs) {
      err = "Unable to open plugins config file: " + path;
      return false;
    }
    std::ostringstream ss;
    ss << ifs.rdbuf();
    raw_out = ss.str();
    return parsePluginsManifestJson(raw_out, viewer_id, out_specs, err);
  }

  inline bool savePluginsManifestFile(const std::string& path, const std::string& raw_json, std::string& err) {
    if (path.empty()) {
      err = "Plugins config path is not configured.";
      return false;
    }
    std::vector<plugin_spec_t> dummy;
    if (!parsePluginsManifestJson(raw_json, "", dummy, err)) {
      return false;
    }
    namespace fs = std::filesystem;
    std::error_code ec;
    fs::path target(path);
    if (fs::exists(target, ec)) {
      fs::path canon = fs::canonical(target, ec);
      if (!ec) target = canon;
    } else if (target.has_parent_path()) {
      fs::create_directories(target.parent_path(), ec);
    }

    std::ofstream ofs(target, std::ios::binary | std::ios::trunc);
    if (!ofs) {
      err = "Failed to open plugins config for writing: " + target.string();
      return false;
    }
    ofs << raw_json;
    if (!raw_json.empty() && raw_json.back() != '\n') ofs << '\n';
    ofs.flush();
    if (!ofs.good()) {
      err = "Failed while writing plugins config: " + target.string();
      return false;
    }
    return true;
  }

} // namespace mpc_navigation
