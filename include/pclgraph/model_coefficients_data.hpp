#pragma once

#include <memory>
#include <utility>

#include <pcl/ModelCoefficients.h>
#include <pcl/sample_consensus/model_types.h>
#include <taskgraph/NodeData.hpp>

namespace pg {

/** \brief 图里传递的模型系数及其 SAC 模型类型。 */
class ModelCoefficientsData final : public tg::NodeData {
 public:
  ModelCoefficientsData() = default;
  ModelCoefficientsData(pcl::ModelCoefficients::Ptr coefficients,
                        pcl::SacModel model_type)
      : _coefficients(std::move(coefficients)), _model_type(model_type) {}

  tg::NodeDataType type() const override {
    return tg::NodeDataType{"model_coefficients", "Model Coefficients"};
  }

  const pcl::ModelCoefficients::Ptr& coefficients() const {
    return _coefficients;
  }
  pcl::SacModel modelType() const { return _model_type; }

 private:
  pcl::ModelCoefficients::Ptr _coefficients;
  pcl::SacModel _model_type = pcl::SACMODEL_PLANE;
};

}  // namespace pg
