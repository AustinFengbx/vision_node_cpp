#pragma once

#include <string>
#include <vector>

#include "params.hpp"

namespace mv {

// 一个可调量的描述：配置键、内存地址、说明、滑条范围。
// hi <= lo 表示不进 tune 滑条（例如像素阈值、内参）。
struct ParamSpec {
  const char* key;
  float* value;
  const char* help;
  float lo, hi, step;
};

// 约定：配置文件是扁平 "key: value" 列表，加载/保存都以本表为准，
// 因此配置里的注释也随表自动生成，删改字段不会和代码脱节。
std::vector<ParamSpec> paramSpecs(Params& p);

bool loadParams(const std::string& path, Params& p);   // 文件缺失返回 false
void saveParams(const std::string& path, Params& p);    // 连同注释整体重写

}  // namespace mv
