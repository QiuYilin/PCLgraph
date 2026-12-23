#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <type_traits>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <pcl/io/pcd_io.h>
#include <pclgraph/nodes/node_categories.hpp>
#include <pclgraph/indices_data.hpp>
#include <pclgraph/model_coefficients_data.hpp>
#include <pclgraph/nodes/nodes.hpp>
#include <pclgraph/nodes/register_nodes.hpp>
#include <pclgraph/pclgraph.hpp>
#include <pclgraph/point_type.hpp>
#include <taskgraph/ControlFlow.hpp>
#include <taskgraph/Controller.hpp>
#include <taskgraph/Error.hpp>
#include <taskgraph/Graph.hpp>
#include <taskgraph/Log.hpp>

namespace {

std::shared_ptr<pcl::PointCloud<pcl::PointXYZ>> MakeXyzCloud() {
  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  for (int i = 0; i < 12; ++i) {
    cloud->push_back(pcl::PointXYZ{static_cast<float>(i % 2),
                                   static_cast<float>(i % 3),
                                   static_cast<float>(i % 4)});
  }
  return cloud;
}

std::shared_ptr<pg::CloudData> MakeXyzData() {
  return std::make_shared<pg::CloudData>(
      MakeXyzCloud(), pg::PointTypeRegistry::Instance().Find(pg::kPointTypeXyz));
}

std::shared_ptr<pg::CloudData> MakeCloudData(
    std::shared_ptr<pcl::PointCloud<pcl::PointXYZ>> cloud) {
  return std::make_shared<pg::CloudData>(
      std::move(cloud),
      pg::PointTypeRegistry::Instance().Find(pg::kPointTypeXyz));
}

std::shared_ptr<pg::CloudData> MakeNormalData(std::size_t count) {
  auto cloud = std::make_shared<pcl::PointCloud<pcl::Normal>>();
  for (std::size_t i = 0; i < count; ++i) {
    pcl::Normal normal;
    normal.normal_x = 0.0f;
    normal.normal_y = 0.0f;
    normal.normal_z = 1.0f;
    normal.curvature = 0.0f;
    cloud->push_back(normal);
  }
  return std::make_shared<pg::CloudData>(
      cloud, pg::PointTypeRegistry::Instance().Find(pg::kPointTypeNormal));
}

std::shared_ptr<pg::CloudData> MakeFpfhData(std::size_t count) {
  auto cloud = std::make_shared<pcl::PointCloud<pcl::FPFHSignature33>>();
  for (std::size_t i = 0; i < count; ++i) {
    pcl::FPFHSignature33 signature{};
    for (std::size_t h = 0; h < 33; ++h) {
      signature.histogram[h] = static_cast<float>(h);
    }
    cloud->push_back(signature);
  }
  return std::make_shared<pg::CloudData>(
      cloud, pg::PointTypeRegistry::Instance().Find(
                 pg::kPointTypeFpfhSignature33));
}

const pg::PclNodeDesc* DescFor(std::string_view type_id) {
  for (const pg::PclNodeDesc* desc : pg::AllPclNodeDescs()) {
    if (desc != nullptr && desc->type_id == type_id) {
      return desc;
    }
  }
  return nullptr;
}

std::shared_ptr<pg::PclAlgorithmNode> MakeNode(std::string_view type_id) {
  const pg::PclNodeDesc* desc = DescFor(type_id);
  if (desc == nullptr) {
    throw std::runtime_error("missing node descriptor: " +
                             std::string(type_id));
  }
  return std::make_shared<pg::PclAlgorithmNode>(desc);
}

bool SetProp(tg::Node& node, std::string_view name, tg::PropertyValue value) {
  const auto& properties = node.getProperties();
  for (std::size_t i = 0; i < properties.size(); ++i) {
    if (properties[i]->name == name) {
      node.setProperty(static_cast<int>(i), std::move(value));
      return true;
    }
  }
  return false;
}

bool WriteXyzPcd(const std::filesystem::path& path) {
  pcl::PCDWriter writer;
  return writer.write(path.string(), *MakeXyzCloud(), false) == 0;
}

bool HasNodeSelector(const tg::Node& node, std::string_view name) {
  for (const auto& property : node.getProperties()) {
    if (property->name == name) {
      return property->hints.placement == tg::PropertyPlacement::Port;
    }
  }
  return false;
}

int PropertyIndex(const tg::Node& node, std::string_view name) {
  const auto& properties = node.getProperties();
  for (std::size_t index = 0; index < properties.size(); ++index) {
    if (properties[index]->name == name) {
      return static_cast<int>(index);
    }
  }
  return -1;
}

int TypeIndex(std::string_view node_type, std::string_view type_id) {
  const pg::PclNodeDesc* desc = DescFor(node_type);
  if (desc == nullptr) {
    return -1;
  }
  for (std::size_t index = 0; index < desc->point_types.size(); ++index) {
    if (desc->point_types[index] == type_id) {
      return static_cast<int>(index);
    }
  }
  return -1;
}

std::vector<std::string_view> TypesOf(std::string_view node_type) {
  const pg::PclNodeDesc* desc = DescFor(node_type);
  return desc == nullptr ? std::vector<std::string_view>{}
                         : desc->point_types;
}

int RegistryIndex(std::string_view id) {
  const auto& types = pg::PointTypeRegistry::Instance().All();
  for (std::size_t index = 0; index < types.size(); ++index) {
    if (types[index].id == id) {
      return static_cast<int>(index);
    }
  }
  return -1;
}

std::string CategoryOf(const tg::Controller& controller,
                       std::string_view type_id) {
  for (const auto& type : controller.nodeTypes()) {
    if (type.type_id == type_id) {
      return type.category;
    }
  }
  return {};
}

const tg::LogRecord* FindLogRecord(const std::vector<tg::LogRecord>& records,
                                   tg::LogCategory category,
                                   std::string_view needle) {
  for (const auto& record : records) {
    if (record.category == category &&
        record.text.find(needle) != std::string::npos) {
      return &record;
    }
  }
  return nullptr;
}

std::shared_ptr<pcl::PointCloud<pcl::PointXYZ>> MakeOrganizedXyzCloud() {
  constexpr int kOrganizedSize = 4;
  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  cloud->width = kOrganizedSize;
  cloud->height = kOrganizedSize;
  cloud->is_dense = true;
  cloud->resize(kOrganizedSize * kOrganizedSize);
  for (int y = 0; y < kOrganizedSize; ++y) {
    for (int x = 0; x < kOrganizedSize; ++x) {
      cloud->at(x, y) = pcl::PointXYZ{static_cast<float>(x),
                                      static_cast<float>(y), 0.0f};
    }
  }
  return cloud;
}

class NodesTest : public ::testing::Test {
 protected:
  void SetUp() override {
    dir_ = std::filesystem::temp_directory_path() / "pclgraph_nodes_tests";
    std::error_code error;
    std::filesystem::remove_all(dir_, error);
    std::filesystem::create_directories(dir_, error);
  }

  std::filesystem::path dir_;
};

TEST_F(NodesTest, ReaderInfersPointTypeFromHeader) {
  const auto path = dir_ / "cloud.pcd";
  ASSERT_TRUE(WriteXyzPcd(path));

  auto reader = MakeNode("pcl.io.reader");
  ASSERT_NE(reader->outputPort(0), nullptr);
  EXPECT_TRUE(reader->outputPort(0)->data_type.id.empty());

  ASSERT_TRUE(SetProp(*reader, "path", path.string()));
  ASSERT_NE(reader->outputPort(0), nullptr);
  EXPECT_EQ(reader->outputPort(0)->data_type.id, pg::kPointTypeXyz);
  EXPECT_EQ(reader->outputPort(0)->data_type.name, "PointXYZ");

  reader->compute();
  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(reader->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  ASSERT_EQ(output->as<pcl::PointXYZ>()->size(), 12u);
}

TEST_F(NodesTest, VoxelGridDownsamples) {
  auto grid = MakeNode("pcl.filter.voxel_grid");
  ASSERT_TRUE(SetProp(*grid, "leaf_x", 2.0));
  ASSERT_TRUE(SetProp(*grid, "leaf_y", 2.0));
  ASSERT_TRUE(SetProp(*grid, "leaf_z", 2.0));
  ASSERT_TRUE(SetProp(*grid, "min_points", 1));

  grid->setInPortData(0, MakeXyzData());
  grid->compute();

  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(grid->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  EXPECT_EQ(output->type().id, pg::kPointTypeXyz);
  EXPECT_GT(output->as<pcl::PointXYZ>()->size(), 0u);
  EXPECT_LT(output->as<pcl::PointXYZ>()->size(), 12u);
}

TEST_F(NodesTest, PassThroughFiltersZRange) {
  auto pass = MakeNode("pcl.filter.passthrough");
  ASSERT_TRUE(SetProp(*pass, "field_name", 2));
  ASSERT_TRUE(SetProp(*pass, "limit_min", -0.5));
  ASSERT_TRUE(SetProp(*pass, "limit_max", 2.5));

  pass->setInPortData(0, MakeXyzData());
  pass->compute();

  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(pass->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  EXPECT_EQ(output->as<pcl::PointXYZ>()->size(), 9u);
}

TEST_F(NodesTest, NormalEstimationProducesPointNormal) {
  auto normal = MakeNode("pcl.features.normal_estimation");
  normal->setInPortData(0, MakeXyzData());
  normal->compute();

  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(normal->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  EXPECT_EQ(output->type().id, pg::kPointTypeXyzNormal);
  ASSERT_EQ(output->as<pcl::PointNormal>()->size(), 12u);
  EXPECT_FLOAT_EQ(output->as<pcl::PointNormal>()->at(1).x, 1.0f);
  EXPECT_FLOAT_EQ(output->as<pcl::PointNormal>()->at(1).z, 1.0f);
}

TEST_F(NodesTest, ConvertChangesPointType) {
  auto convert = MakeNode("pcl.tool.convert");
  const int output_index = TypeIndex("pcl.tool.convert",
                                     pg::kPointTypeXyzNormal);
  ASSERT_GE(output_index, 0);
  ASSERT_TRUE(SetProp(*convert, "output_type", output_index));
  convert->setInPortData(0, MakeXyzData());
  convert->compute();

  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(convert->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  EXPECT_EQ(output->type().id, pg::kPointTypeXyzNormal);
  ASSERT_EQ(output->as<pcl::PointNormal>()->size(), 12u);
}

TEST_F(NodesTest, WriterWritesPcd) {
  const auto path = dir_ / "out.pcd";
  auto writer = MakeNode("pcl.io.writer");
  ASSERT_TRUE(SetProp(*writer, "path", path.string()));
  ASSERT_TRUE(SetProp(*writer, "input_type", 0));
  writer->setInPortData(0, MakeXyzData());
  writer->compute();
  EXPECT_TRUE(std::filesystem::exists(path));
}

TEST_F(NodesTest, ReaderInfersFromPlyRoundTrip) {
  const auto path = dir_ / "out.ply";
  auto writer = MakeNode("pcl.io.writer");
  ASSERT_TRUE(SetProp(*writer, "path", path.string()));
  ASSERT_TRUE(SetProp(*writer, "input_type", 0));
  ASSERT_TRUE(SetProp(*writer, "format", 2));
  writer->setInPortData(0, MakeXyzData());
  writer->compute();
  ASSERT_TRUE(std::filesystem::exists(path));

  auto reader = MakeNode("pcl.io.reader");
  ASSERT_TRUE(SetProp(*reader, "path", path.string()));
  ASSERT_NE(reader->outputPort(0), nullptr);
  EXPECT_EQ(reader->outputPort(0)->data_type.id, pg::kPointTypeXyz);
  reader->compute();
  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(reader->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  EXPECT_EQ(output->as<pcl::PointXYZ>()->size(), 12u);
}

TEST_F(NodesTest, TypeSelectorsUsePortPlacement) {
  for (const pg::PclNodeDesc* desc : pg::AllPclNodeDescs()) {
    auto node = std::make_shared<pg::PclAlgorithmNode>(desc);
    for (const pg::PropertySpec& spec : desc->properties) {
      if (spec.choices == pg::PointTypeChoiceSource::None) {
        continue;
      }
      const int index = PropertyIndex(*node, spec.name);
      ASSERT_GE(index, 0) << desc->type_id;
      const auto& property = node->getProperties()[index];
      EXPECT_EQ(property->hints.placement,
                tg::PropertyPlacement::Port)
          << desc->type_id << " / " << spec.name;
      EXPECT_EQ(property->hints.editor, tg::PropertyEditor::Enum)
          << desc->type_id << " / " << spec.name;
      EXPECT_FALSE(property->hints.choices.empty())
          << desc->type_id << " / " << spec.name;
    }

    const auto selector_for = [](const pg::PortSpec& port) {
      if (!port.selector.empty()) {
        return port.selector;
      }
      if (port.type.kind == pg::PortTypeRuleKind::Selected ||
          port.type.kind == pg::PortTypeRuleKind::SelectedAuto) {
        return port.type.property;
      }
      return std::string_view{};
    };
    for (std::size_t index = 0; index < desc->inputs.size(); ++index) {
      const std::string_view selector = selector_for(desc->inputs[index]);
      const int expected = selector.empty() ? -1 : PropertyIndex(*node, selector);
      EXPECT_EQ(node->portTypeProperty(tg::PortType::In,
                                       static_cast<unsigned int>(index)),
                expected)
          << desc->type_id << " input " << index;
    }
    for (std::size_t index = 0; index < desc->outputs.size(); ++index) {
      const std::string_view selector = selector_for(desc->outputs[index]);
      const int expected = selector.empty() ? -1 : PropertyIndex(*node, selector);
      EXPECT_EQ(node->portTypeProperty(tg::PortType::Out,
                                       static_cast<unsigned int>(index)),
                expected)
          << desc->type_id << " output " << index;
    }
  }

  auto reader = MakeNode("pcl.io.reader");
  EXPECT_TRUE(HasNodeSelector(*reader, "point_type"));
  EXPECT_EQ(reader->portTypeProperty(tg::PortType::Out, 0),
            PropertyIndex(*reader, "point_type"));

  auto convert = MakeNode("pcl.tool.convert");
  EXPECT_TRUE(HasNodeSelector(*convert, "input_type"));
  EXPECT_TRUE(HasNodeSelector(*convert, "output_type"));
  EXPECT_EQ(convert->portTypeProperty(tg::PortType::In, 0),
            PropertyIndex(*convert, "input_type"));
  EXPECT_EQ(convert->portTypeProperty(tg::PortType::Out, 0),
            PropertyIndex(*convert, "output_type"));

  auto sift = MakeNode("pcl.keypoints.sift");
  EXPECT_FALSE(HasNodeSelector(*sift, "point_type"));
  EXPECT_EQ(sift->portTypeProperty(tg::PortType::In, 0), -1);
  EXPECT_EQ(sift->portTypeProperty(tg::PortType::Out, 0), -1);
}

TEST_F(NodesTest, MedianFilterRequiresOrganized) {
  auto node = MakeNode("pcl.filter.median_filter");
  ASSERT_TRUE(SetProp(*node, "window_size", 3));

  node->setInPortData(0, MakeXyzData());
  EXPECT_THROW(node->compute(), tg::NodeError);

  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  cloud->width = 4;
  cloud->height = 4;
  cloud->is_dense = true;
  cloud->resize(16);
  for (int y = 0; y < 4; ++y) {
    for (int x = 0; x < 4; ++x) {
      cloud->at(x, y) = pcl::PointXYZ{static_cast<float>(x),
                                      static_cast<float>(y), 0.0f};
    }
  }
  cloud->at(1, 1).z = 10.0f;
  node->setInPortData(0, MakeCloudData(cloud));
  node->compute();

  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(node->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  EXPECT_EQ(output->as<pcl::PointXYZ>()->size(), 16u);
}

TEST_F(NodesTest, RadiusOutlierRemovalDropsIsolatedPoint) {
  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  for (int i = 0; i < 5; ++i) {
    cloud->push_back(pcl::PointXYZ{0.001f * static_cast<float>(i), 0.0f, 0.0f});
  }
  cloud->push_back(pcl::PointXYZ{10.0f, 10.0f, 10.0f});

  auto node = MakeNode("pcl.filter.radius_outlier_removal");
  ASSERT_TRUE(SetProp(*node, "search_radius", 0.2));
  ASSERT_TRUE(SetProp(*node, "min_neighbors", 2));
  node->setInPortData(0, MakeCloudData(cloud));
  node->compute();

  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(node->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  EXPECT_EQ(output->as<pcl::PointXYZ>()->size(), 5u);
}

TEST_F(NodesTest, CropBoxFiltersKnownBounds) {
  auto node = MakeNode("pcl.filter.crop_box");
  ASSERT_TRUE(SetProp(*node, "min_x", 0.0));
  ASSERT_TRUE(SetProp(*node, "min_y", 0.0));
  ASSERT_TRUE(SetProp(*node, "min_z", 0.0));
  ASSERT_TRUE(SetProp(*node, "max_x", 0.5));
  ASSERT_TRUE(SetProp(*node, "max_y", 1.5));
  ASSERT_TRUE(SetProp(*node, "max_z", 1.5));
  node->setInPortData(0, MakeXyzData());
  node->compute();

  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(node->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  EXPECT_EQ(output->as<pcl::PointXYZ>()->size(), 2u);
}

TEST_F(NodesTest, ApproximateVoxelGridDownsamples) {
  auto node = MakeNode("pcl.filter.approximate_voxel_grid");
  ASSERT_TRUE(SetProp(*node, "leaf_x", 2.0));
  ASSERT_TRUE(SetProp(*node, "leaf_y", 2.0));
  ASSERT_TRUE(SetProp(*node, "leaf_z", 2.0));
  node->setInPortData(0, MakeXyzData());
  node->compute();

  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(node->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  EXPECT_GT(output->as<pcl::PointXYZ>()->size(), 0u);
  EXPECT_LT(output->as<pcl::PointXYZ>()->size(), 12u);
}

TEST_F(NodesTest, UniformSamplingDownsamples) {
  auto node = MakeNode("pcl.filter.uniform_sampling");
  ASSERT_TRUE(SetProp(*node, "search_radius", 1.5));
  node->setInPortData(0, MakeXyzData());
  node->compute();

  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(node->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  EXPECT_GT(output->as<pcl::PointXYZ>()->size(), 0u);
  EXPECT_LT(output->as<pcl::PointXYZ>()->size(), 12u);
}

TEST_F(NodesTest, FarthestPointSamplingSelectsPoints) {
  auto node = MakeNode("pcl.filter.farthest_point_sampling");
  ASSERT_TRUE(SetProp(*node, "sample", 5));
  ASSERT_TRUE(SetProp(*node, "seed", 0));
  node->setInPortData(0, MakeXyzData());
  node->compute();

  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(node->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  EXPECT_EQ(output->type().id, pg::kPointTypeXyz);
  EXPECT_EQ(output->as<pcl::PointXYZ>()->size(), 5u);
}

TEST_F(NodesTest, GridMinimumDownsamples) {
  auto node = MakeNode("pcl.filter.grid_minimum");
  ASSERT_TRUE(SetProp(*node, "resolution", 2.0));
  node->setInPortData(0, MakeXyzData());
  node->compute();

  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(node->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  EXPECT_EQ(output->type().id, pg::kPointTypeXyz);
  EXPECT_GT(output->as<pcl::PointXYZ>()->size(), 0u);
  EXPECT_LT(output->as<pcl::PointXYZ>()->size(), 12u);
}

TEST_F(NodesTest, LocalMaximumDownsamples) {
  auto node = MakeNode("pcl.filter.local_maximum");
  ASSERT_TRUE(SetProp(*node, "radius", 0.5));
  node->setInPortData(0, MakeXyzData());
  node->compute();

  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(node->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  EXPECT_EQ(output->type().id, pg::kPointTypeXyz);
  EXPECT_GT(output->as<pcl::PointXYZ>()->size(), 0u);
  EXPECT_LE(output->as<pcl::PointXYZ>()->size(), 12u);
}

TEST_F(NodesTest, RandomSampleSelectsPoints) {
  auto node = MakeNode("pcl.filter.random_sample");
  ASSERT_TRUE(SetProp(*node, "sample", 5));
  ASSERT_TRUE(SetProp(*node, "seed", 0));
  node->setInPortData(0, MakeXyzData());
  node->compute();

  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(node->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  EXPECT_EQ(output->type().id, pg::kPointTypeXyz);
  EXPECT_EQ(output->as<pcl::PointXYZ>()->size(), 5u);
}

TEST_F(NodesTest, StatisticalOutlierRemovalFiltersOutlier) {
  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  for (int i = 0; i < 10; ++i) {
    cloud->push_back(pcl::PointXYZ{0.01f * static_cast<float>(i), 0.0f, 0.0f});
  }
  cloud->push_back(pcl::PointXYZ{20.0f, 20.0f, 20.0f});

  auto node = MakeNode("pcl.filter.statistical_outlier_removal");
  ASSERT_TRUE(SetProp(*node, "mean_k", 3));
  ASSERT_TRUE(SetProp(*node, "stddev_mul_thresh", 0.1));
  node->setInPortData(0, MakeCloudData(cloud));
  node->compute();

  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(node->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  EXPECT_EQ(output->type().id, pg::kPointTypeXyz);
  EXPECT_LT(output->as<pcl::PointXYZ>()->size(), cloud->size());
  EXPECT_GT(output->as<pcl::PointXYZ>()->size(), 0u);
}

TEST_F(NodesTest, FastBilateralFilterNonOmpRequiresOrganized) {
  auto node = MakeNode("pcl.filter.fast_bilateral_filter");
  node->setInPortData(0, MakeXyzData());
  EXPECT_THROW(node->compute(), tg::NodeError);

  node->setInPortData(0, MakeCloudData(MakeOrganizedXyzCloud()));
  node->compute();
  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(node->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  EXPECT_EQ(output->type().id, pg::kPointTypeXyz);
  EXPECT_EQ(output->as<pcl::PointXYZ>()->size(), 16u);
}

TEST_F(NodesTest, RemoveNanDropsInvalidPoints) {
  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  cloud->is_dense = false;
  cloud->push_back(pcl::PointXYZ{0.0f, 0.0f, 0.0f});
  cloud->push_back(pcl::PointXYZ{std::numeric_limits<float>::quiet_NaN(), 0.0f,
                                 0.0f});

  auto node = MakeNode("pcl.filter.remove_nan");
  node->setInPortData(0, MakeCloudData(cloud));
  node->compute();

  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(node->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  EXPECT_EQ(output->as<pcl::PointXYZ>()->size(), 1u);
}

TEST_F(NodesTest, FilterSupportsPclExtendedTypes) {
  auto& registry = pg::PointTypeRegistry::Instance();

  auto xyz_l_cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZL>>();
  xyz_l_cloud->push_back(pcl::PointXYZL{0.0f, 0.0f, 0.0f, 7u});
  xyz_l_cloud->push_back(pcl::PointXYZL{1.0f, 1.0f, 1.0f, 8u});
  const auto xyz_l_data = std::make_shared<pg::CloudData>(
      xyz_l_cloud, registry.Find(pg::kPointTypeXyzL));

  auto grid = MakeNode("pcl.filter.voxel_grid");
  ASSERT_TRUE(SetProp(*grid, "point_type",
                      TypeIndex("pcl.filter.voxel_grid",
                                pg::kPointTypeXyzL)));
  grid->setInPortData(0, xyz_l_data);
  grid->compute();
  const auto xyz_l_out =
      std::dynamic_pointer_cast<pg::CloudData>(grid->getOutPortData(0));
  ASSERT_NE(xyz_l_out, nullptr);
  EXPECT_EQ(xyz_l_out->type().id, pg::kPointTypeXyzL);

  auto surfel_cloud = std::make_shared<pcl::PointCloud<pcl::PointSurfel>>();
  pcl::PointSurfel surfel;
  surfel.x = 0.0f;
  surfel.y = 0.0f;
  surfel.z = 0.0f;
  surfel.normal_x = 0.0f;
  surfel.normal_y = 0.0f;
  surfel.normal_z = 1.0f;
  surfel.rgba = 0xffffffffu;
  surfel.radius = 0.01f;
  surfel.confidence = 1.0f;
  surfel.curvature = 0.0f;
  surfel_cloud->push_back(surfel);
  const auto surfel_data = std::make_shared<pg::CloudData>(
      surfel_cloud, registry.Find(pg::kPointTypeSurfel));

  auto surfel_grid = MakeNode("pcl.filter.voxel_grid");
  ASSERT_TRUE(SetProp(*surfel_grid, "point_type",
                      TypeIndex("pcl.filter.voxel_grid",
                                pg::kPointTypeSurfel)));
  surfel_grid->setInPortData(0, surfel_data);
  surfel_grid->compute();
  const auto surfel_out =
      std::dynamic_pointer_cast<pg::CloudData>(surfel_grid->getOutPortData(0));
  ASSERT_NE(surfel_out, nullptr);
  EXPECT_EQ(surfel_out->type().id, pg::kPointTypeSurfel);
}

TEST_F(NodesTest, NormalEstimationUsesPclPrecompiledPairs) {
  auto& registry = pg::PointTypeRegistry::Instance();
  const auto ids = TypesOf("pcl.features.normal_estimation");
  EXPECT_NE(std::find(ids.begin(), ids.end(), pg::kPointTypeXyzi), ids.end());
  EXPECT_EQ(std::find(ids.begin(), ids.end(), pg::kPointTypeXyziNormal),
            ids.end());

  auto xyzi_cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
  auto rgb_cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZRGB>>();
  for (int i = 0; i < 12; ++i) {
    xyzi_cloud->push_back(
        pcl::PointXYZI{static_cast<float>(i % 2), static_cast<float>(i % 3),
                       static_cast<float>(i % 4), 1.0f});
    pcl::PointXYZRGB point;
    point.x = static_cast<float>(i % 2);
    point.y = static_cast<float>(i % 3);
    point.z = static_cast<float>(i % 4);
    point.r = 10;
    point.g = 20;
    point.b = 30;
    rgb_cloud->push_back(point);
  }

  const auto xyzi_data = std::make_shared<pg::CloudData>(
      xyzi_cloud, registry.Find(pg::kPointTypeXyzi));
  auto xyzi_node = MakeNode("pcl.features.normal_estimation");
  ASSERT_TRUE(SetProp(*xyzi_node, "input_type",
                      TypeIndex("pcl.features.normal_estimation",
                                pg::kPointTypeXyzi)));
  xyzi_node->setInPortData(0, xyzi_data);
  xyzi_node->compute();
  const auto xyzi_out =
      std::dynamic_pointer_cast<pg::CloudData>(xyzi_node->getOutPortData(0));
  ASSERT_NE(xyzi_out, nullptr);
  EXPECT_EQ(xyzi_out->type().id, pg::kPointTypeXyzNormal);

  const auto rgb_data = std::make_shared<pg::CloudData>(
      rgb_cloud, registry.Find(pg::kPointTypeXyzRgb));
  auto rgb_node = MakeNode("pcl.features.normal_estimation");
  ASSERT_TRUE(SetProp(*rgb_node, "input_type",
                      TypeIndex("pcl.features.normal_estimation",
                                pg::kPointTypeXyzRgb)));
  rgb_node->setInPortData(0, rgb_data);
  rgb_node->compute();
  const auto rgb_out =
      std::dynamic_pointer_cast<pg::CloudData>(rgb_node->getOutPortData(0));
  ASSERT_NE(rgb_out, nullptr);
  EXPECT_EQ(rgb_out->type().id, pg::kPointTypeXyzRgbNormal);
}

TEST_F(NodesTest, ReaderInfersXyzLFromHeader) {
  const auto path = dir_ / "labeled.pcd";
  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZL>>();
  cloud->push_back(pcl::PointXYZL{0.0f, 0.0f, 0.0f, 1u});
  cloud->push_back(pcl::PointXYZL{1.0f, 1.0f, 1.0f, 2u});
  pcl::PCDWriter writer;
  ASSERT_EQ(writer.write(path.string(), *cloud, false), 0);

  auto reader = MakeNode("pcl.io.reader");
  ASSERT_TRUE(SetProp(*reader, "path", path.string()));
  ASSERT_NE(reader->outputPort(0), nullptr);
  EXPECT_EQ(reader->outputPort(0)->data_type.id, pg::kPointTypeXyzL);
  reader->compute();
  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(reader->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  EXPECT_EQ(output->as<pcl::PointXYZL>()->size(), 2u);
}

TEST_F(NodesTest, BilateralFilterUsesPclTypeList) {
  const auto ids = TypesOf("pcl.filter.bilateral_filter");
  ASSERT_EQ(ids.size(), 2u);
  EXPECT_NE(std::find(ids.begin(), ids.end(), pg::kPointTypeXyzi), ids.end());
  EXPECT_NE(std::find(ids.begin(), ids.end(), pg::kPointTypeXyziNormal),
            ids.end());

  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
  cloud->width = 4;
  cloud->height = 4;
  cloud->is_dense = true;
  cloud->resize(16);
  for (int y = 0; y < 4; ++y) {
    for (int x = 0; x < 4; ++x) {
      cloud->at(x, y) = pcl::PointXYZI{static_cast<float>(x),
                                       static_cast<float>(y), 0.0f, 1.0f};
    }
  }
  const auto input = std::make_shared<pg::CloudData>(
      cloud, pg::PointTypeRegistry::Instance().Find(pg::kPointTypeXyzi));

  auto node = MakeNode("pcl.filter.bilateral_filter");
  ASSERT_TRUE(SetProp(*node, "point_type",
                      TypeIndex("pcl.filter.bilateral_filter",
                                pg::kPointTypeXyzi)));
  node->setInPortData(0, input);
  node->compute();

  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(node->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  EXPECT_EQ(output->type().id, pg::kPointTypeXyzi);
  EXPECT_EQ(output->as<pcl::PointXYZI>()->size(), 16u);
}

TEST_F(NodesTest, FastBilateralFilterRequiresOrganized) {
  const auto ids = TypesOf("pcl.filter.fast_bilateral_filter_omp");
  ASSERT_EQ(ids.size(), 3u);
  EXPECT_NE(std::find(ids.begin(), ids.end(), pg::kPointTypeXyz), ids.end());
  EXPECT_NE(std::find(ids.begin(), ids.end(), pg::kPointTypeXyzRgb),
            ids.end());
  EXPECT_NE(std::find(ids.begin(), ids.end(), pg::kPointTypeXyzRgba),
            ids.end());

  auto node = MakeNode("pcl.filter.fast_bilateral_filter_omp");
  node->setInPortData(0, MakeXyzData());
  EXPECT_THROW(node->compute(), tg::NodeError);

  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  cloud->width = 4;
  cloud->height = 4;
  cloud->is_dense = true;
  cloud->resize(16);
  for (int y = 0; y < 4; ++y) {
    for (int x = 0; x < 4; ++x) {
      cloud->at(x, y) = pcl::PointXYZ{static_cast<float>(x),
                                      static_cast<float>(y), 0.0f};
    }
  }
  const auto input = std::make_shared<pg::CloudData>(
      cloud, pg::PointTypeRegistry::Instance().Find(pg::kPointTypeXyz));
  node->setInPortData(0, input);
  node->compute();
  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(node->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  EXPECT_EQ(output->type().id, pg::kPointTypeXyz);
  EXPECT_EQ(output->as<pcl::PointXYZ>()->size(), 16u);
}

TEST_F(NodesTest, ShadowPointsFiltersUsingNormals) {
  const auto ids = TypesOf("pcl.filter.shadow_points");
  ASSERT_EQ(ids.size(), 18u);
  EXPECT_NE(std::find(ids.begin(), ids.end(), pg::kPointTypeXyzi), ids.end());
  EXPECT_NE(std::find(ids.begin(), ids.end(), pg::kPointTypeSurfel),
            ids.end());

  auto node = MakeNode("pcl.filter.shadow_points");
  ASSERT_TRUE(SetProp(*node, "threshold", 0.0));
  node->setInPortData(0, MakeXyzData());
  node->setInPortData(1, MakeNormalData(12));
  node->compute();

  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(node->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  EXPECT_EQ(output->type().id, pg::kPointTypeXyz);
  EXPECT_EQ(output->as<pcl::PointXYZ>()->size(), 12u);
}

TEST_F(NodesTest, CovarianceSamplingSelectsRequestedCount) {
  const auto ids = TypesOf("pcl.filter.covariance_sampling");
  ASSERT_EQ(ids.size(), 5u);
  EXPECT_NE(std::find(ids.begin(), ids.end(), pg::kPointTypeXyz), ids.end());
  EXPECT_NE(std::find(ids.begin(), ids.end(), pg::kPointTypeXyzRgba),
            ids.end());

  auto node = MakeNode("pcl.filter.covariance_sampling");
  ASSERT_TRUE(SetProp(*node, "number_samples", 5));
  node->setInPortData(0, MakeXyzData());
  node->setInPortData(1, MakeNormalData(12));
  node->compute();

  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(node->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  EXPECT_EQ(output->type().id, pg::kPointTypeXyz);
  EXPECT_EQ(output->as<pcl::PointXYZ>()->size(), 5u);
}

TEST_F(NodesTest, NormalsInputsAreValidated) {
  const auto cloud = MakeXyzData();

  auto shadow = MakeNode("pcl.filter.shadow_points");
  shadow->setInPortData(0, cloud);
  EXPECT_THROW(shadow->compute(), tg::NodeError);

  shadow->setInPortData(1, MakeNormalData(11));
  EXPECT_THROW(shadow->compute(), tg::NodeError);

  auto covariance = MakeNode("pcl.filter.covariance_sampling");
  ASSERT_TRUE(SetProp(*covariance, "number_samples", 100));
  covariance->setInPortData(0, cloud);
  covariance->setInPortData(1, MakeNormalData(12));
  EXPECT_THROW(covariance->compute(), tg::NodeError);
}

TEST_F(NodesTest, FpfhEstimationComputesSignatures) {
  const auto ids = TypesOf("pcl.features.fpfh");
  ASSERT_EQ(ids.size(), 5u);
  EXPECT_NE(std::find(ids.begin(), ids.end(), pg::kPointTypeXyz), ids.end());
  EXPECT_NE(std::find(ids.begin(), ids.end(), pg::kPointTypeXyzi), ids.end());
  EXPECT_NE(std::find(ids.begin(), ids.end(), pg::kPointTypeXyzRgb),
            ids.end());
  EXPECT_NE(std::find(ids.begin(), ids.end(), pg::kPointTypeXyzRgba),
            ids.end());
  EXPECT_NE(std::find(ids.begin(), ids.end(), pg::kPointTypeXyzNormal),
            ids.end());
  EXPECT_EQ(std::find(ids.begin(), ids.end(), pg::kPointTypeSurfel),
            ids.end());

  auto node = MakeNode("pcl.features.fpfh");
  node->setInPortData(0, MakeXyzData());
  node->setInPortData(1, MakeNormalData(12));
  node->compute();

  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(node->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  EXPECT_EQ(output->type().id, pg::kPointTypeFpfhSignature33);
  EXPECT_EQ(output->as<pcl::FPFHSignature33>()->size(), 12u);
}

TEST_F(NodesTest, FpfhValidatesNormals) {
  auto node = MakeNode("pcl.features.fpfh");
  node->setInPortData(0, MakeXyzData());
  EXPECT_THROW(node->compute(), tg::NodeError);

  node->setInPortData(1, MakeNormalData(11));
  EXPECT_THROW(node->compute(), tg::NodeError);
}

TEST_F(NodesTest, NewFilterNodesAreRegistered) {
  const std::vector<std::string_view> ids{
      "pcl.filter.sampling_surface_normal",
      "pcl.filter.frustum_culling",
      "pcl.filter.voxel_grid_label",
      "pcl.filter.extract_indices",
      "pcl.filter.project_inliers",
      "pcl.filter.model_outlier_removal",
      "pcl.filter.conditional_removal",
      "pcl.filter.crop_hull",
      "pcl.filter.normal_refinement",
      "pcl.filter.voxel_grid_covariance",
      "pcl.filter.voxel_grid_occlusion_estimation",
      "pcl.segmentation.sac_segmentation",
      "pcl.surface.convex_hull",
      "pcl.surface.concave_hull",
  };
  for (const auto id : ids) {
    EXPECT_NE(DescFor(id), nullptr) << id;
  }
}

TEST_F(NodesTest, NewNodesExposeDataTypePorts) {
  const auto* sac = DescFor("pcl.segmentation.sac_segmentation");
  ASSERT_NE(sac, nullptr);
  ASSERT_EQ(sac->outputs.size(), 2u);
  EXPECT_EQ(sac->outputs[0].type.kind, pg::PortTypeRuleKind::Indices);
  EXPECT_EQ(sac->outputs[1].type.kind,
            pg::PortTypeRuleKind::ModelCoefficients);

  const auto* extract = DescFor("pcl.filter.extract_indices");
  ASSERT_NE(extract, nullptr);
  ASSERT_EQ(extract->inputs.size(), 2u);
  EXPECT_EQ(extract->inputs[1].type.kind, pg::PortTypeRuleKind::Indices);

  const auto* hull = DescFor("pcl.surface.convex_hull");
  ASSERT_NE(hull, nullptr);
  ASSERT_EQ(hull->outputs.size(), 2u);
  EXPECT_EQ(hull->outputs[0].type.kind, pg::PortTypeRuleKind::PolygonMesh);
}

TEST_F(NodesTest, NewFilterNodesUseNoteSubcategories) {
  tg::Controller controller;
  pg::RegisterPclNodes(controller);
  EXPECT_EQ(CategoryOf(controller, "pcl.filter.crop_hull"), "3D/filters/roi");
  EXPECT_EQ(CategoryOf(controller, "pcl.filter.voxel_grid_label"),
            "3D/filters/sampling");
  EXPECT_EQ(CategoryOf(controller, "pcl.filter.model_outlier_removal"),
            "3D/filters/denoising");
  EXPECT_EQ(CategoryOf(controller, "pcl.filter.project_inliers"),
            "3D/filters/other");
  EXPECT_EQ(CategoryOf(controller, "pcl.segmentation.sac_segmentation"),
            "3D/segmentation");
  EXPECT_EQ(CategoryOf(controller, "pcl.surface.convex_hull"), "3D/surface");
}

TEST_F(NodesTest, ExtractIndicesSelectsRequestedPoints) {
  auto node = MakeNode("pcl.filter.extract_indices");
  node->setInPortData(0, MakeXyzData());
  node->setInPortData(
      1, std::make_shared<pg::IndicesData>(pcl::Indices{0, 2, 4, 6, 8, 10}));
  node->compute();

  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(node->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  EXPECT_EQ(output->as<pcl::PointXYZ>()->size(), 6u);
}

TEST_F(NodesTest, ExtractIndicesRejectsOutOfRangeIndices) {
  auto node = MakeNode("pcl.filter.extract_indices");
  node->setInPortData(0, MakeXyzData());
  node->setInPortData(
      1, std::make_shared<pg::IndicesData>(pcl::Indices{0, 12}));
  EXPECT_THROW(node->compute(), tg::NodeError);
}

TEST_F(NodesTest, ModelOutlierRemovalRejectsEmptyCoefficients) {
  auto node = MakeNode("pcl.filter.model_outlier_removal");
  node->setInPortData(0, MakeXyzData());
  auto coefficients = std::make_shared<pcl::ModelCoefficients>();
  node->setInPortData(
      1, std::make_shared<pg::ModelCoefficientsData>(
             coefficients, pcl::SACMODEL_PLANE));
  EXPECT_THROW(node->compute(), tg::NodeError);
}

TEST_F(NodesTest, SamplingSurfaceNormalDefaultProducesOutput) {
  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointNormal>>();
  for (int y = 0; y < 10; ++y) {
    for (int x = 0; x < 10; ++x) {
      pcl::PointNormal point{};
      point.x = 0.01f * static_cast<float>(x);
      point.y = 0.01f * static_cast<float>(y);
      point.normal_z = 1.0f;
      cloud->push_back(point);
    }
  }
  const auto data = std::make_shared<pg::CloudData>(
      cloud, pg::PointTypeRegistry::Instance().Find(pg::kPointTypeXyzNormal));

  auto node = MakeNode("pcl.filter.sampling_surface_normal");
  node->setInPortData(0, data);
  node->compute();

  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(node->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  EXPECT_GT(output->as<pcl::PointNormal>()->size(), 0u);
}

TEST_F(NodesTest, ConditionalRemovalKeepsMatchingField) {
  auto node = MakeNode("pcl.filter.conditional_removal");
  ASSERT_TRUE(SetProp(*node, "field", 0));
  ASSERT_TRUE(SetProp(*node, "op", 0));
  ASSERT_TRUE(SetProp(*node, "value", 0.5));
  node->setInPortData(0, MakeXyzData());
  node->compute();

  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(node->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  EXPECT_EQ(output->as<pcl::PointXYZ>()->size(), 6u);
}

TEST_F(NodesTest, VoxelGridLabelDownsamplesLabelCloud) {
  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZRGBL>>();
  for (int i = 0; i < 12; ++i) {
    pcl::PointXYZRGBL point;
    point.x = static_cast<float>(i % 2);
    point.y = static_cast<float>(i % 3);
    point.z = static_cast<float>(i % 4);
    point.label = static_cast<std::uint32_t>(i);
    cloud->push_back(point);
  }
  const auto data = std::make_shared<pg::CloudData>(
      cloud,
      pg::PointTypeRegistry::Instance().Find(pg::kPointTypeXyzRgbL));

  auto node = MakeNode("pcl.filter.voxel_grid_label");
  ASSERT_TRUE(SetProp(*node, "leaf_x", 2.0));
  ASSERT_TRUE(SetProp(*node, "leaf_y", 2.0));
  ASSERT_TRUE(SetProp(*node, "leaf_z", 2.0));
  node->setInPortData(0, data);
  node->compute();

  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(node->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  EXPECT_GT(output->as<pcl::PointXYZRGBL>()->size(), 0u);
  EXPECT_LT(output->as<pcl::PointXYZRGBL>()->size(), 12u);
}

TEST(TransformData, ExposesTypeAndMatrix) {
  pg::TransformData data;
  EXPECT_EQ(data.type().id, "transform");
  EXPECT_EQ(data.type().name, "Transform");
  Eigen::Matrix4f matrix = Eigen::Matrix4f::Identity();
  matrix(0, 3) = 0.5f;
  data.setMatrix(matrix);
  EXPECT_FLOAT_EQ(data.matrix()(0, 3), 0.5f);
}

TEST(TransformData, SummarizesTranslationAndRotation) {
  constexpr float kHalfTurn = 3.14159265358979323846f / 2.0f;
  Eigen::Matrix4f matrix = Eigen::Matrix4f::Identity();
  matrix.block<3, 1>(0, 3) << 0.1f, -0.06f, 0.08f;
  matrix.block<3, 3>(0, 0) =
      Eigen::AngleAxisf(kHalfTurn, Eigen::Vector3f::UnitZ()).toRotationMatrix();

  const pg::TransformData data(matrix);
  const std::string text = data.debugSummary();
  EXPECT_NE(text.find("t=(0.10,-0.06,0.08)"), std::string::npos) << text;
  EXPECT_NE(text.find("angle=90.0deg"), std::string::npos) << text;
  EXPECT_NE(text.find("axis=("), std::string::npos) << text;
}

TEST(PointTypeRegistry, RegistersSummaryForEveryType) {
  for (const auto& desc : pg::PointTypeRegistry::Instance().All()) {
    EXPECT_FALSE(desc.display_name.empty()) << desc.id;
    EXPECT_NE(desc.summary, nullptr) << desc.id;
  }
}

TEST(CloudDataSummary, ReportsPointsAndFields) {
  const auto xyz = MakeXyzData();
  EXPECT_EQ(xyz->pointCount(), 12u);
  const std::string xyz_text = xyz->debugSummary();
  EXPECT_NE(xyz_text.find("PointXYZ"), std::string::npos) << xyz_text;
  EXPECT_NE(xyz_text.find("12 pts"), std::string::npos) << xyz_text;
  EXPECT_NE(xyz_text.find("unorganized"), std::string::npos) << xyz_text;
  EXPECT_NE(xyz_text.find("fields=xyz"), std::string::npos) << xyz_text;

  const auto normals = MakeNormalData(12);
  EXPECT_EQ(normals->pointCount(), 12u);
  const std::string normal_text = normals->debugSummary();
  EXPECT_NE(normal_text.find("12 pts"), std::string::npos) << normal_text;
  EXPECT_NE(normal_text.find("normal"), std::string::npos) << normal_text;
  EXPECT_NE(normal_text.find("curvature"), std::string::npos) << normal_text;

  const auto fpfh = MakeFpfhData(7);
  EXPECT_EQ(fpfh->pointCount(), 7u);
  const std::string fpfh_text = fpfh->debugSummary();
  EXPECT_NE(fpfh_text.find("FPFHSignature33"), std::string::npos) << fpfh_text;
  EXPECT_NE(fpfh_text.find("7 features"), std::string::npos) << fpfh_text;
  EXPECT_NE(fpfh_text.find("fields=fpfh33"), std::string::npos) << fpfh_text;
}

TEST(CloudDataSummary, ReportsOrganizedGrid) {
  const auto organized = MakeCloudData(MakeOrganizedXyzCloud());
  EXPECT_EQ(organized->pointCount(), 16u);
  const std::string text = organized->debugSummary();
  EXPECT_NE(text.find("16 pts"), std::string::npos) << text;
  EXPECT_NE(text.find("organized 4x4"), std::string::npos) << text;
}

TEST_F(NodesTest, ExecuteLogsCloudSummary) {
  const auto input_path = dir_ / "log_in.pcd";
  ASSERT_TRUE(WriteXyzPcd(input_path));

  auto reader = MakeNode("pcl.io.reader");
  ASSERT_TRUE(SetProp(*reader, "path", input_path.string()));
  reader->refreshPortTypes();

  auto grid = MakeNode("pcl.filter.voxel_grid");
  ASSERT_TRUE(SetProp(*grid, "leaf_x", 2.0));
  ASSERT_TRUE(SetProp(*grid, "leaf_y", 2.0));
  ASSERT_TRUE(SetProp(*grid, "leaf_z", 2.0));

  tg::Controller controller;
  auto graph = controller.createGraph("log");
  auto start = std::make_shared<tg::StartNode>();
  graph->addNode(start);
  graph->addNode(reader);
  graph->addNode(grid);
  ASSERT_TRUE(graph->connect(reader->outputPort(0), grid->inputPort(0)));
  ASSERT_TRUE(graph->connectControl(start, reader));
  ASSERT_TRUE(graph->connectControl(reader, grid));

  tg::clearLogRecords();
  tg::SetLogConfig(tg::LogConfig{tg::LogLevel::Info, tg::kAllLogCategories});
  controller.run(*graph);

  std::vector<tg::LogRecord> records;
  tg::copyLogRecordsSince(0, records);
  tg::SetLogConfig(tg::LogConfig{});
  tg::clearLogRecords();

  EXPECT_NE(
      FindLogRecord(records, tg::LogCategory::Data, "property 'leaf_x'="),
      nullptr);
  const tg::LogRecord* output =
      FindLogRecord(records, tg::LogCategory::Data, "out[0]");
  ASSERT_NE(output, nullptr);
  EXPECT_NE(output->text.find("PointXYZ("), std::string::npos) << output->text;
  EXPECT_NE(FindLogRecord(records, tg::LogCategory::Timing, "took"), nullptr);
}

TEST_F(NodesTest, IcpRecoversTranslation) {
  const auto ids = TypesOf("pcl.registration.icp_point_to_point");
  ASSERT_EQ(ids.size(), 3u);
  EXPECT_NE(std::find(ids.begin(), ids.end(), pg::kPointTypeXyz), ids.end());
  EXPECT_NE(std::find(ids.begin(), ids.end(), pg::kPointTypeXyzi), ids.end());
  EXPECT_NE(std::find(ids.begin(), ids.end(), pg::kPointTypeXyzRgb),
            ids.end());

  auto source_cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  for (float x : {-0.2f, 0.2f}) {
    for (float y : {-0.2f, 0.2f}) {
      for (float z : {-0.2f, 0.2f}) {
        source_cloud->push_back(pcl::PointXYZ{x, y, z});
      }
    }
  }
  source_cloud->push_back(pcl::PointXYZ{0.01f, 0.02f, 0.03f});

  auto target_cloud =
      std::make_shared<pcl::PointCloud<pcl::PointXYZ>>(*source_cloud);
  for (auto& point : target_cloud->points) {
    point.x += 0.05f;
    point.y += 0.02f;
  }

  const auto source = MakeCloudData(source_cloud);
  const auto target = MakeCloudData(target_cloud);

  auto node = MakeNode("pcl.registration.icp_point_to_point");
  ASSERT_TRUE(SetProp(*node, "max_correspondence_distance", 1.0));
  ASSERT_TRUE(SetProp(*node, "max_iterations", 50));
  node->setInPortData(0, source);
  node->setInPortData(1, target);
  node->compute();

  const auto aligned =
      std::dynamic_pointer_cast<pg::CloudData>(node->getOutPortData(0));
  ASSERT_NE(aligned, nullptr);
  EXPECT_EQ(aligned->type().id, pg::kPointTypeXyz);
  EXPECT_EQ(aligned->as<pcl::PointXYZ>()->size(), 9u);

  const auto transform =
      std::dynamic_pointer_cast<pg::TransformData>(node->getOutPortData(1));
  ASSERT_NE(transform, nullptr);
  EXPECT_NEAR(transform->matrix()(0, 3), 0.05, 0.02);
  EXPECT_NEAR(transform->matrix()(1, 3), 0.02, 0.02);
}

TEST_F(NodesTest, IcpValidatesInputs) {
  const auto source = MakeXyzData();

  auto node = MakeNode("pcl.registration.icp_point_to_point");
  node->setInPortData(0, source);
  EXPECT_THROW(node->compute(), tg::NodeError);

  auto xyzi_cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
  xyzi_cloud->push_back(pcl::PointXYZI{0.0f, 0.0f, 0.0f, 1.0f});
  const auto xyzi_target = std::make_shared<pg::CloudData>(
      xyzi_cloud, pg::PointTypeRegistry::Instance().Find(pg::kPointTypeXyzi));
  node->setInPortData(1, xyzi_target);
  EXPECT_THROW(node->compute(), tg::NodeError);
}

TEST_F(NodesTest, NdtRecoversTranslation) {
  const auto ids = TypesOf("pcl.registration.ndt");
  ASSERT_EQ(ids.size(), 3u);
  EXPECT_NE(std::find(ids.begin(), ids.end(), pg::kPointTypeXyz), ids.end());
  EXPECT_NE(std::find(ids.begin(), ids.end(), pg::kPointTypeXyzi), ids.end());
  EXPECT_NE(std::find(ids.begin(), ids.end(), pg::kPointTypeXyzRgb),
            ids.end());

  auto source_cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  for (int iy = 0; iy < 10; ++iy) {
    for (int ix = 0; ix < 10; ++ix) {
      source_cloud->push_back(
          pcl::PointXYZ{0.2f * static_cast<float>(ix),
                        0.2f * static_cast<float>(iy), 0.0f});
    }
  }
  auto target_cloud =
      std::make_shared<pcl::PointCloud<pcl::PointXYZ>>(*source_cloud);
  for (auto& point : target_cloud->points) {
    point.x += 1.0f;
  }

  auto node = MakeNode("pcl.registration.ndt");
  ASSERT_TRUE(SetProp(*node, "resolution", 1.0));
  ASSERT_TRUE(SetProp(*node, "step_size", 0.1));
  ASSERT_TRUE(SetProp(*node, "max_iterations", 30));
  node->setInPortData(0, MakeCloudData(source_cloud));
  node->setInPortData(1, MakeCloudData(target_cloud));
  node->compute();

  const auto transform =
      std::dynamic_pointer_cast<pg::TransformData>(node->getOutPortData(0));
  ASSERT_NE(transform, nullptr);
  EXPECT_NEAR(transform->matrix()(0, 3), 1.0, 0.25);
}

TEST_F(NodesTest, TransformPointCloudAppliesMatrix) {
  const auto cloud = MakeXyzData();
  Eigen::Matrix4f matrix = Eigen::Matrix4f::Identity();
  matrix(0, 3) = 1.0f;
  matrix(1, 3) = 2.0f;
  matrix(2, 3) = 3.0f;
  const auto transform = std::make_shared<pg::TransformData>(matrix);

  auto node = MakeNode("pcl.tool.transform_point_cloud");
  node->setInPortData(0, cloud);
  node->setInPortData(1, transform);
  node->compute();

  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(node->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  EXPECT_EQ(output->type().id, pg::kPointTypeXyz);
  ASSERT_EQ(output->as<pcl::PointXYZ>()->size(), 12u);
  EXPECT_FLOAT_EQ(output->as<pcl::PointXYZ>()->at(0).x, 1.0f);
  EXPECT_FLOAT_EQ(output->as<pcl::PointXYZ>()->at(0).y, 2.0f);
  EXPECT_FLOAT_EQ(output->as<pcl::PointXYZ>()->at(0).z, 3.0f);
}

TEST_F(NodesTest, TransformPointCloudValidatesTransform) {
  auto node = MakeNode("pcl.tool.transform_point_cloud");
  node->setInPortData(0, MakeXyzData());
  EXPECT_THROW(node->compute(), tg::NodeError);
}

TEST(DoubleData, ExposesTypeAndValue) {
  static_assert(std::is_same_v<pg::DoubleData::Payload, double>);
  pg::DoubleData data;
  EXPECT_EQ(data.type().id, "double");
  EXPECT_EQ(data.type().name, "Double");
  data.setValue(0.25);
  EXPECT_DOUBLE_EQ(data.value(), 0.25);

  tg::PropertyValue property_value;
  ASSERT_TRUE(data.tryAsPropertyValue(property_value));
  EXPECT_DOUBLE_EQ(std::get<double>(property_value), 0.25);
}

TEST_F(NodesTest, ConcatenateFieldsAddsNormals) {
  auto node = MakeNode("pcl.io.concatenate_fields");
  node->setInPortData(0, MakeXyzData());
  node->setInPortData(1, MakeNormalData(12));
  node->compute();

  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(node->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  EXPECT_EQ(output->type().id, pg::kPointTypeXyzNormal);
  ASSERT_EQ(output->as<pcl::PointNormal>()->size(), 12u);
  EXPECT_FLOAT_EQ(output->as<pcl::PointNormal>()->at(0).normal_z, 1.0f);

  auto xyzi_cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
  for (int i = 0; i < 12; ++i) {
    xyzi_cloud->push_back(
        pcl::PointXYZI{static_cast<float>(i % 2), static_cast<float>(i % 3),
                       static_cast<float>(i % 4), 1.0f});
  }
  const auto xyzi_data = std::make_shared<pg::CloudData>(
      xyzi_cloud, pg::PointTypeRegistry::Instance().Find(
                      pg::kPointTypeXyzi));
  auto xyzi_node = MakeNode("pcl.io.concatenate_fields");
  ASSERT_TRUE(SetProp(*xyzi_node, "point_type",
                      TypeIndex("pcl.io.concatenate_fields",
                                pg::kPointTypeXyzi)));
  xyzi_node->setInPortData(0, xyzi_data);
  xyzi_node->setInPortData(1, MakeNormalData(12));
  xyzi_node->compute();
  const auto xyzi_output =
      std::dynamic_pointer_cast<pg::CloudData>(xyzi_node->getOutPortData(0));
  ASSERT_NE(xyzi_output, nullptr);
  EXPECT_EQ(xyzi_output->type().id, pg::kPointTypeXyziNormal);
}

TEST_F(NodesTest, MergeConcatenatesSameType) {
  auto node = MakeNode("pcl.io.merge");
  node->setInPortData(0, MakeXyzData());
  node->setInPortData(1, MakeXyzData());
  node->compute();

  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(node->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  EXPECT_EQ(output->type().id, pg::kPointTypeXyz);
  EXPECT_EQ(output->as<pcl::PointXYZ>()->size(), 24u);
}

TEST_F(NodesTest, MergeRejectsDifferentTypes) {
  auto xyzi_cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
  xyzi_cloud->push_back(pcl::PointXYZI{0.0f, 0.0f, 0.0f, 1.0f});
  const auto xyzi_data = std::make_shared<pg::CloudData>(
      xyzi_cloud, pg::PointTypeRegistry::Instance().Find(
                      pg::kPointTypeXyzi));

  auto node = MakeNode("pcl.io.merge");
  node->setInPortData(0, MakeXyzData());
  node->setInPortData(1, xyzi_data);
  EXPECT_THROW(node->compute(), tg::NodeError);
}

TEST_F(NodesTest, CalcModelResoEstimatesSpacing) {
  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  for (int y = 0; y < 10; ++y) {
    for (int x = 0; x < 10; ++x) {
      cloud->push_back(pcl::PointXYZ{0.1f * static_cast<float>(x),
                                     0.1f * static_cast<float>(y), 0.0f});
    }
  }

  auto node = MakeNode("pcl.tool.calc_model_reso");
  ASSERT_TRUE(SetProp(*node, "k", 10));
  node->setInPortData(0, MakeCloudData(cloud));
  node->compute();

  const auto value =
      std::dynamic_pointer_cast<pg::DoubleData>(node->getOutPortData(0));
  ASSERT_NE(value, nullptr);
  EXPECT_EQ(value->type().id, "double");
  EXPECT_NEAR(value->value(), 0.1, 0.02);

  auto empty = MakeNode("pcl.tool.calc_model_reso");
  EXPECT_THROW(empty->compute(), tg::NodeError);
}

TEST_F(NodesTest, CalcModelResoAveragesUnevenSpacing) {
  constexpr float kNearSpacing = 0.1f;
  constexpr float kFarSpacing = 0.4f;
  constexpr int kSearchNeighbors = 2;
  constexpr int kDuplicateGroupSize = kSearchNeighbors;
  constexpr int kGapCount = 2;
  constexpr float kClusterOffset = 10.0f;
  constexpr double kMeanTolerance = 1.0e-4;

  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  cloud->push_back(pcl::PointXYZ{0.0f, 0.0f, 0.0f});
  cloud->push_back(pcl::PointXYZ{kNearSpacing, 0.0f, 0.0f});
  cloud->push_back(pcl::PointXYZ{kClusterOffset, 0.0f, 0.0f});
  cloud->push_back(pcl::PointXYZ{kClusterOffset + kFarSpacing, 0.0f, 0.0f});
  const pcl::PointXYZ duplicate{0.0f, kClusterOffset, 0.0f};
  for (int copy = 0; copy < kDuplicateGroupSize; ++copy) {
    cloud->push_back(duplicate);
  }

  auto node = MakeNode("pcl.tool.calc_model_reso");
  ASSERT_TRUE(SetProp(*node, "k", kSearchNeighbors));
  node->setInPortData(0, MakeCloudData(cloud));
  node->compute();

  const auto value =
      std::dynamic_pointer_cast<pg::DoubleData>(node->getOutPortData(0));
  ASSERT_NE(value, nullptr);
  const double expected_mean =
      (static_cast<double>(kNearSpacing) + static_cast<double>(kFarSpacing)) /
      static_cast<double>(kGapCount);
  EXPECT_NEAR(value->value(), expected_mean, kMeanTolerance);
}

TEST_F(NodesTest, EuclideanClusterExtractionSplitsTwoGroups) {
  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  constexpr int kFirstGroup = 5;
  constexpr int kSecondGroup = 4;
  constexpr float kSpacing = 0.004f;
  constexpr float kSecondOffset = 0.1f;
  for (int i = 0; i < kFirstGroup; ++i) {
    cloud->push_back(
        pcl::PointXYZ{kSpacing * static_cast<float>(i), 0.0f, 0.0f});
  }
  for (int i = 0; i < kSecondGroup; ++i) {
    cloud->push_back(
        pcl::PointXYZ{kSecondOffset + kSpacing * static_cast<float>(i), 0.0f,
                      0.0f});
  }

  auto node = MakeNode("pcl.segmentation.euclidean_cluster_extraction");
  ASSERT_TRUE(SetProp(*node, "cluster_tolerance", 0.01));
  ASSERT_TRUE(SetProp(*node, "min_cluster_size", 3));
  ASSERT_TRUE(SetProp(*node, "max_cluster_size", 1000));
  node->setInPortData(0, MakeCloudData(cloud));
  node->compute();

  const auto count =
      std::dynamic_pointer_cast<pg::DoubleData>(node->getOutPortData(1));
  const auto largest_size =
      std::dynamic_pointer_cast<pg::DoubleData>(node->getOutPortData(2));
  const auto indices =
      std::dynamic_pointer_cast<pg::IndicesData>(node->getOutPortData(0));
  ASSERT_NE(count, nullptr);
  ASSERT_NE(largest_size, nullptr);
  ASSERT_NE(indices, nullptr);
  EXPECT_DOUBLE_EQ(count->value(), 2.0);
  EXPECT_DOUBLE_EQ(largest_size->value(), static_cast<double>(kFirstGroup));
  ASSERT_EQ(indices->indices().size(),
            static_cast<std::size_t>(kFirstGroup));
  for (const pcl::index_t index : indices->indices()) {
    EXPECT_LT(static_cast<int>(index), kFirstGroup);
  }
}

TEST_F(NodesTest, PointCountCountsFinitePoints) {
  auto node = MakeNode("pcl.tool.point_count");
  node->setInPortData(0, MakeXyzData());
  node->compute();

  const auto count =
      std::dynamic_pointer_cast<pg::DoubleData>(node->getOutPortData(0));
  ASSERT_NE(count, nullptr);
  EXPECT_DOUBLE_EQ(count->value(), 12.0);
}

TEST_F(NodesTest, AxisExtentMeasuresThinWall) {
  constexpr float kHalfThickness = 0.001f;
  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  for (float z : {-kHalfThickness, kHalfThickness}) {
    for (int y = 0; y < 3; ++y) {
      for (int x = 0; x < 3; ++x) {
        cloud->push_back(
            pcl::PointXYZ{static_cast<float>(x), static_cast<float>(y), z});
      }
    }
  }

  auto node = MakeNode("pcl.tool.axis_extent");
  ASSERT_TRUE(SetProp(*node, "axis", 2));
  node->setInPortData(0, MakeCloudData(cloud));
  node->compute();

  const auto extent =
      std::dynamic_pointer_cast<pg::DoubleData>(node->getOutPortData(0));
  ASSERT_NE(extent, nullptr);
  EXPECT_NEAR(extent->value(), 0.002, 1.0e-6);

  auto empty = MakeNode("pcl.tool.axis_extent");
  empty->setInPortData(0, std::make_shared<pg::CloudData>(
                              std::make_shared<pcl::PointCloud<pcl::PointXYZ>>(),
                              pg::PointTypeRegistry::Instance().Find(
                                  pg::kPointTypeXyz)));
  EXPECT_THROW(empty->compute(), tg::NodeError);
}

TEST_F(NodesTest, RetentionRatioComparesFiniteCounts) {
  auto before = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  auto after = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  constexpr int kBeforeCount = 10;
  constexpr int kAfterCount = 4;
  for (int i = 0; i < kBeforeCount; ++i) {
    const pcl::PointXYZ point{0.01f * static_cast<float>(i), 0.0f, 0.0f};
    before->push_back(point);
    if (i < kAfterCount) {
      after->push_back(point);
    }
  }

  auto node = MakeNode("pcl.tool.retention_ratio");
  node->setInPortData(0, MakeCloudData(before));
  node->setInPortData(1, MakeCloudData(after));
  node->compute();

  const auto ratio =
      std::dynamic_pointer_cast<pg::DoubleData>(node->getOutPortData(0));
  ASSERT_NE(ratio, nullptr);
  EXPECT_DOUBLE_EQ(ratio->value(),
                   static_cast<double>(kAfterCount) /
                       static_cast<double>(kBeforeCount));

  auto empty_before = MakeNode("pcl.tool.retention_ratio");
  empty_before->setInPortData(
      0, std::make_shared<pg::CloudData>(
             std::make_shared<pcl::PointCloud<pcl::PointXYZ>>(),
             pg::PointTypeRegistry::Instance().Find(pg::kPointTypeXyz)));
  empty_before->setInPortData(1, MakeCloudData(after));
  EXPECT_THROW(empty_before->compute(), tg::NodeError);
}

TEST_F(NodesTest, ControlFlowBranchSelectsWriter) {
  const auto input_path = dir_ / "branch_in.pcd";
  const auto then_path = dir_ / "branch_then.pcd";
  const auto else_path = dir_ / "branch_else.pcd";
  ASSERT_TRUE(WriteXyzPcd(input_path));

  auto reader = MakeNode("pcl.io.reader");
  ASSERT_TRUE(SetProp(*reader, "path", input_path.string()));
  reader->refreshPortTypes();

  auto count = MakeNode("pcl.tool.point_count");
  using Compare = tg::Compare<pg::DoubleData>;
  auto compare = std::make_shared<Compare>();
  ASSERT_TRUE(SetProp(*compare, Compare::kThresholdProperty, 10.0));
  ASSERT_TRUE(
      SetProp(*compare, Compare::kOperatorProperty, Compare::kOpGreater));
  auto branch = std::make_shared<tg::BranchNode>();

  auto then_writer = MakeNode("pcl.io.writer");
  ASSERT_TRUE(SetProp(*then_writer, "path", then_path.string()));
  ASSERT_TRUE(SetProp(*then_writer, "input_type", 0));
  auto else_writer = MakeNode("pcl.io.writer");
  ASSERT_TRUE(SetProp(*else_writer, "path", else_path.string()));
  ASSERT_TRUE(SetProp(*else_writer, "input_type", 0));

  tg::Controller controller;
  auto graph = controller.createGraph("branch");
  auto start = std::make_shared<tg::StartNode>();
  graph->addNode(start);
  graph->addNode(reader);
  graph->addNode(count);
  graph->addNode(compare);
  graph->addNode(branch);
  graph->addNode(then_writer);
  graph->addNode(else_writer);

  ASSERT_TRUE(graph->connect(reader->outputPort(0), count->inputPort(0)));
  ASSERT_TRUE(graph->connect(count->outputPort(0), compare->inputPort(0)));
  ASSERT_TRUE(graph->connect(compare->outputPort(0), branch->inputPort(0)));
  ASSERT_TRUE(graph->connect(reader->outputPort(0), then_writer->inputPort(0)));
  ASSERT_TRUE(graph->connect(reader->outputPort(0), else_writer->inputPort(0)));

  ASSERT_TRUE(graph->connectControl(start, reader));
  ASSERT_TRUE(graph->connectControl(reader, count));
  ASSERT_TRUE(graph->connectControl(count, compare));
  ASSERT_TRUE(graph->connectControl(compare, branch));
  ASSERT_TRUE(graph->connectControl(branch->then_out, then_writer));
  ASSERT_TRUE(graph->connectControl(branch->else_out, else_writer));

  controller.run(*graph);

  EXPECT_TRUE(std::filesystem::exists(then_path));
  EXPECT_FALSE(std::filesystem::exists(else_path));
}

TEST_F(NodesTest, SacIaAlignsPointClouds) {
  const auto source = MakeXyzData();
  const auto target = MakeXyzData();

  auto node = MakeNode("pcl.registration.sac_ia");
  ASSERT_TRUE(SetProp(*node, "max_iterations", 3));
  node->setInPortData(0, source);
  node->setInPortData(1, MakeFpfhData(12));
  node->setInPortData(2, target);
  node->setInPortData(3, MakeFpfhData(12));
  node->compute();

  const auto aligned =
      std::dynamic_pointer_cast<pg::CloudData>(node->getOutPortData(0));
  const auto transform =
      std::dynamic_pointer_cast<pg::TransformData>(node->getOutPortData(1));
  ASSERT_NE(aligned, nullptr);
  ASSERT_NE(transform, nullptr);
  EXPECT_EQ(aligned->type().id, pg::kPointTypeXyz);
  EXPECT_EQ(aligned->as<pcl::PointXYZ>()->size(), 12u);
  EXPECT_TRUE(transform->matrix().allFinite());

  auto missing = MakeNode("pcl.registration.sac_ia");
  missing->setInPortData(0, source);
  missing->setInPortData(2, target);
  EXPECT_THROW(missing->compute(), tg::NodeError);
}

TEST_F(NodesTest, SiftKeypointFindsPoints) {
  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
  for (int z = 0; z < 3; ++z) {
    for (int y = 0; y < 10; ++y) {
      for (int x = 0; x < 10; ++x) {
        pcl::PointXYZI point;
        point.x = 0.02f * static_cast<float>(x);
        point.y = 0.02f * static_cast<float>(y);
        point.z = 0.02f * static_cast<float>(z);
        point.intensity = static_cast<float>(z * 10 + x + y);
        cloud->push_back(point);
      }
    }
  }
  const auto input = std::make_shared<pg::CloudData>(
      cloud, pg::PointTypeRegistry::Instance().Find(pg::kPointTypeXyzi));

  auto node = MakeNode("pcl.keypoints.sift");
  node->setInPortData(0, input);
  node->compute();

  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(node->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  EXPECT_EQ(output->type().id, pg::kPointTypeXyz);
  EXPECT_LE(output->as<pcl::PointXYZ>()->size(), cloud->size());
}

TEST_F(NodesTest, IssKeypointFindsPoints) {
  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  for (int z = 0; z < 8; ++z) {
    for (int y = 0; y < 8; ++y) {
      for (int x = 0; x < 8; ++x) {
        cloud->push_back(pcl::PointXYZ{0.02f * static_cast<float>(x),
                                       0.02f * static_cast<float>(y),
                                       0.02f * static_cast<float>(z)});
      }
    }
  }

  auto node = MakeNode("pcl.keypoints.iss_3d");
  ASSERT_TRUE(SetProp(*node, "salient_radius", 0.08));
  ASSERT_TRUE(SetProp(*node, "non_max_radius", 0.04));
  ASSERT_TRUE(SetProp(*node, "normal_radius", 0.08));
  ASSERT_TRUE(SetProp(*node, "border_radius", 0.04));
  node->setInPortData(0, MakeCloudData(cloud));
  node->compute();

  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(node->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  EXPECT_EQ(output->type().id, pg::kPointTypeXyz);
  EXPECT_LE(output->as<pcl::PointXYZ>()->size(), cloud->size());
}

TEST_F(NodesTest, HarrisKeypointNeedsNormals) {
  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  for (int y = 0; y < 10; ++y) {
    for (int x = 0; x < 10; ++x) {
      cloud->push_back(pcl::PointXYZ{0.02f * static_cast<float>(x),
                                     0.02f * static_cast<float>(y),
                                     0.01f * static_cast<float>((x + y) % 3)});
    }
  }
  const auto input = MakeCloudData(cloud);
  const auto normals = MakeNormalData(cloud->size());

  auto node = MakeNode("pcl.keypoints.harris_3d");
  ASSERT_TRUE(SetProp(*node, "non_max_suppression", false));
  node->setInPortData(0, input);
  node->setInPortData(1, normals);
  node->compute();

  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(node->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  EXPECT_EQ(output->type().id, pg::kPointTypeXyzi);
  EXPECT_LE(output->as<pcl::PointXYZI>()->size(), cloud->size());

  auto missing = MakeNode("pcl.keypoints.harris_3d");
  missing->setInPortData(0, input);
  EXPECT_THROW(missing->compute(), tg::NodeError);
}

TEST_F(NodesTest, NormalSpaceSamplingNeedsMatchingNormals) {
  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  for (int i = 0; i < 100; ++i) {
    cloud->push_back(pcl::PointXYZ{0.01f * static_cast<float>(i % 10),
                                   0.01f * static_cast<float>(i / 10),
                                   0.0f});
  }
  const auto input = MakeCloudData(cloud);
  const auto normals = MakeNormalData(cloud->size());

  auto node = MakeNode("pcl.filter.normal_space_sampling");
  ASSERT_TRUE(SetProp(*node, "sample", 32));
  ASSERT_TRUE(SetProp(*node, "bins_x", 4));
  ASSERT_TRUE(SetProp(*node, "bins_y", 4));
  ASSERT_TRUE(SetProp(*node, "bins_z", 4));
  node->setInPortData(0, input);
  node->setInPortData(1, normals);
  node->compute();

  const auto output =
      std::dynamic_pointer_cast<pg::CloudData>(node->getOutPortData(0));
  ASSERT_NE(output, nullptr);
  EXPECT_EQ(output->type().id, pg::kPointTypeXyz);
  EXPECT_LE(output->as<pcl::PointXYZ>()->size(), 32u);
  EXPECT_GT(output->as<pcl::PointXYZ>()->size(), 0u);

  auto bad = MakeNode("pcl.filter.normal_space_sampling");
  bad->setInPortData(0, input);
  bad->setInPortData(1, MakeNormalData(cloud->size() - 1));
  EXPECT_THROW(bad->compute(), tg::NodeError);
}

TEST_F(NodesTest, FpcsAlignsSmallCloud) {
  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  for (int y = 0; y < 6; ++y) {
    for (int x = 0; x < 6; ++x) {
      cloud->push_back(pcl::PointXYZ{0.05f * static_cast<float>(x),
                                     0.05f * static_cast<float>(y),
                                     0.01f * static_cast<float>((x * y) % 3)});
    }
  }
  const auto source = MakeCloudData(cloud);
  const auto target = MakeCloudData(cloud);

  auto node = MakeNode("pcl.registration.fpcs");
  ASSERT_TRUE(SetProp(*node, "ransac_iterations", 10));
  ASSERT_TRUE(SetProp(*node, "max_runtime", 1));
  node->setInPortData(0, source);
  node->setInPortData(1, target);
  node->compute();

  const auto aligned =
      std::dynamic_pointer_cast<pg::CloudData>(node->getOutPortData(0));
  const auto transform =
      std::dynamic_pointer_cast<pg::TransformData>(node->getOutPortData(1));
  ASSERT_NE(aligned, nullptr);
  ASSERT_NE(transform, nullptr);
  EXPECT_EQ(aligned->type().id, pg::kPointTypeXyz);
  EXPECT_TRUE(transform->matrix().allFinite());

  auto missing = MakeNode("pcl.registration.fpcs");
  missing->setInPortData(0, source);
  EXPECT_THROW(missing->compute(), tg::NodeError);

  auto missing_normals = MakeNode("pcl.registration.fpcs");
  ASSERT_TRUE(SetProp(*missing_normals, "use_normals", true));
  missing_normals->setInPortData(0, source);
  missing_normals->setInPortData(1, target);
  EXPECT_THROW(missing_normals->compute(), tg::NodeError);
}

TEST_F(NodesTest, IcpPointToPlaneAlignsPointNormals) {
  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointNormal>>();
  for (int i = 0; i < 30; ++i) {
    const float angle = 0.37f * static_cast<float>(i);
    const float x = 0.3f * std::cos(angle);
    const float y = 0.3f * std::sin(angle);
    const float z = 0.02f * static_cast<float>(i % 7);
    pcl::PointNormal point;
    point.x = x;
    point.y = y;
    point.z = z;
    const float length = std::sqrt(x * x + y * y + (z + 0.1f) * (z + 0.1f));
    point.normal_x = x / length;
    point.normal_y = y / length;
    point.normal_z = (z + 0.1f) / length;
    point.curvature = 0.0f;
    cloud->push_back(point);
  }
  const auto input = std::make_shared<pg::CloudData>(
      cloud,
      pg::PointTypeRegistry::Instance().Find(pg::kPointTypeXyzNormal));

  auto node = MakeNode("pcl.registration.icp_point_to_plane");
  ASSERT_TRUE(SetProp(*node, "max_iterations", 5));
  ASSERT_TRUE(SetProp(*node, "max_correspondence_distance", 0.2));
  node->setInPortData(0, input);
  node->setInPortData(1, input);
  node->compute();

  const auto aligned =
      std::dynamic_pointer_cast<pg::CloudData>(node->getOutPortData(0));
  const auto transform =
      std::dynamic_pointer_cast<pg::TransformData>(node->getOutPortData(1));
  ASSERT_NE(aligned, nullptr);
  ASSERT_NE(transform, nullptr);
  EXPECT_EQ(aligned->type().id, pg::kPointTypeXyzNormal);
  EXPECT_EQ(aligned->as<pcl::PointNormal>()->size(), cloud->size());
  EXPECT_TRUE(transform->matrix().allFinite());
}

TEST_F(NodesTest, RegistersNodeTypes) {
  tg::Controller controller;
  pg::RegisterPclNodes(controller);
  EXPECT_TRUE(controller.hasNodeType("pcl.io.reader"));
  EXPECT_TRUE(controller.hasNodeType("pcl.io.writer"));
  EXPECT_TRUE(controller.hasNodeType("pcl.io.concatenate_fields"));
  EXPECT_TRUE(controller.hasNodeType("pcl.io.merge"));
  EXPECT_TRUE(controller.hasNodeType("pcl.filter.voxel_grid"));
  EXPECT_TRUE(controller.hasNodeType("pcl.filter.passthrough"));
  EXPECT_TRUE(controller.hasNodeType("pcl.filter.median_filter"));
  EXPECT_TRUE(controller.hasNodeType("pcl.filter.radius_outlier_removal"));
  EXPECT_TRUE(controller.hasNodeType("pcl.filter.crop_box"));
  EXPECT_TRUE(controller.hasNodeType("pcl.filter.approximate_voxel_grid"));
  EXPECT_TRUE(controller.hasNodeType("pcl.filter.uniform_sampling"));
  EXPECT_TRUE(controller.hasNodeType("pcl.filter.remove_nan"));
  EXPECT_TRUE(controller.hasNodeType("pcl.filter.farthest_point_sampling"));
  EXPECT_TRUE(controller.hasNodeType("pcl.filter.grid_minimum"));
  EXPECT_TRUE(controller.hasNodeType("pcl.filter.local_maximum"));
  EXPECT_TRUE(controller.hasNodeType("pcl.filter.random_sample"));
  EXPECT_TRUE(controller.hasNodeType("pcl.filter.statistical_outlier_removal"));
  EXPECT_TRUE(controller.hasNodeType("pcl.filter.fast_bilateral_filter"));
  EXPECT_TRUE(controller.hasNodeType("pcl.filter.bilateral_filter"));
  EXPECT_TRUE(controller.hasNodeType("pcl.filter.fast_bilateral_filter_omp"));
  EXPECT_TRUE(controller.hasNodeType("pcl.filter.shadow_points"));
  EXPECT_TRUE(controller.hasNodeType("pcl.filter.covariance_sampling"));
  EXPECT_TRUE(controller.hasNodeType("pcl.features.normal_estimation"));
  EXPECT_TRUE(controller.hasNodeType("pcl.features.fpfh"));
  EXPECT_TRUE(controller.hasNodeType("pcl.tool.convert"));
  EXPECT_TRUE(controller.hasNodeType("pcl.registration.icp_point_to_point"));
  EXPECT_TRUE(controller.hasNodeType("pcl.registration.ndt"));
  EXPECT_TRUE(controller.hasNodeType("pcl.registration.sac_ia"));
  EXPECT_TRUE(controller.hasNodeType("pcl.tool.transform_point_cloud"));
  EXPECT_TRUE(controller.hasNodeType("pcl.tool.calc_model_reso"));
  EXPECT_TRUE(controller.hasNodeType("pcl.keypoints.sift"));
  EXPECT_TRUE(controller.hasNodeType("pcl.keypoints.iss_3d"));
  EXPECT_TRUE(controller.hasNodeType("pcl.keypoints.harris_3d"));
  EXPECT_TRUE(controller.hasNodeType("pcl.filter.normal_space_sampling"));
  EXPECT_TRUE(controller.hasNodeType("pcl.registration.fpcs"));
  EXPECT_TRUE(controller.hasNodeType("pcl.registration.icp_point_to_plane"));
  EXPECT_TRUE(
      controller.hasNodeType("pcl.segmentation.euclidean_cluster_extraction"));
  EXPECT_TRUE(controller.hasNodeType("pcl.tool.point_count"));
  EXPECT_TRUE(controller.hasNodeType("pcl.tool.axis_extent"));
  EXPECT_TRUE(controller.hasNodeType("pcl.tool.retention_ratio"));

  EXPECT_TRUE(controller.hasNodeType("StartNode"));
  EXPECT_TRUE(controller.hasNodeType("BranchNode"));
  EXPECT_TRUE(controller.hasNodeType("ForLoopNode"));
  EXPECT_TRUE(controller.hasNodeType("WhileLoopNode"));
  EXPECT_TRUE(controller.hasNodeType("Compare"));
  EXPECT_TRUE(controller.hasNodeType("BoolAnd"));
  EXPECT_TRUE(controller.hasNodeType("BoolOr"));
  EXPECT_TRUE(controller.hasNodeType("BoolNot"));

  EXPECT_EQ(CategoryOf(controller, "pcl.io.reader"), pg::kCategoryIo);
  EXPECT_EQ(CategoryOf(controller, "pcl.io.writer"), pg::kCategoryIo);
  EXPECT_EQ(CategoryOf(controller, "pcl.io.concatenate_fields"),
            pg::kCategoryIo);
  EXPECT_EQ(CategoryOf(controller, "pcl.io.merge"), pg::kCategoryIo);
  EXPECT_EQ(CategoryOf(controller, "pcl.filter.voxel_grid"),
            pg::kCategoryFilters);
  EXPECT_EQ(CategoryOf(controller, "pcl.filter.passthrough"),
            pg::kCategoryFilters);
  EXPECT_EQ(CategoryOf(controller, "pcl.features.normal_estimation"),
            pg::kCategoryFeatures);
  EXPECT_EQ(CategoryOf(controller, "pcl.keypoints.sift"),
            pg::kCategoryKeypoints);
  EXPECT_EQ(CategoryOf(controller, "pcl.registration.ndt"),
            pg::kCategoryRegistration);
  EXPECT_EQ(CategoryOf(controller, "pcl.tool.convert"), pg::kCategoryTool);
  EXPECT_EQ(CategoryOf(controller, "pcl.tool.point_count"), "3D/tool");
  EXPECT_EQ(CategoryOf(controller, "BranchNode"), "Flow");

  for (const auto& type : controller.nodeTypes()) {
    EXPECT_FALSE(type.caption.empty()) << type.type_id;
    EXPECT_FALSE(type.category.empty()) << type.type_id;
    EXPECT_FALSE(type.text.category_zh.empty()) << type.type_id;
    EXPECT_FALSE(type.text.description_en.empty()) << type.type_id;
    EXPECT_FALSE(type.text.description_zh.empty()) << type.type_id;
  }
}

TEST_F(NodesTest, NodeDescriptionsAreUtf8) {
  tg::Controller controller;
  pg::RegisterPclNodes(controller);
  bool found_reader = false;
  for (const auto& type : controller.nodeTypes()) {
    EXPECT_FALSE(type.text.description_zh.empty()) << type.type_id;
    if (type.type_id == "pcl.io.reader") {
      found_reader = true;
      EXPECT_EQ(type.text.description_zh.rfind(u8"\u8bfb\u53d6", 0), 0u)
          << type.text.description_zh;
    }
  }
  EXPECT_TRUE(found_reader);
}

TEST_F(NodesTest, StrictTypeMatchingRejectsMismatchedEdge) {
  const auto path = dir_ / "cloud.pcd";
  ASSERT_TRUE(WriteXyzPcd(path));

  auto reader = MakeNode("pcl.io.reader");
  ASSERT_TRUE(SetProp(*reader, "path", path.string()));
  reader->refreshPortTypes();

  auto grid = MakeNode("pcl.filter.voxel_grid");
  ASSERT_TRUE(SetProp(*grid, "point_type",
                      TypeIndex("pcl.filter.voxel_grid",
                                pg::kPointTypeXyzRgba)));

  tg::Graph graph("strict");
  graph.addNode(reader);
  graph.addNode(grid);
  EXPECT_FALSE(graph.connect(reader->outputPort(0), grid->inputPort(0)));

  ASSERT_TRUE(SetProp(*grid, "point_type",
                      TypeIndex("pcl.filter.voxel_grid", pg::kPointTypeXyz)));
  EXPECT_TRUE(graph.connect(reader->outputPort(0), grid->inputPort(0)));
}

TEST_F(NodesTest, RunsReaderGridWriterGraph) {
  const auto input_path = dir_ / "in.pcd";
  const auto output_path = dir_ / "out_graph.pcd";
  ASSERT_TRUE(WriteXyzPcd(input_path));

  auto reader = MakeNode("pcl.io.reader");
  ASSERT_TRUE(SetProp(*reader, "path", input_path.string()));
  reader->refreshPortTypes();

  auto grid = MakeNode("pcl.filter.voxel_grid");
  ASSERT_TRUE(SetProp(*grid, "leaf_x", 2.0));
  ASSERT_TRUE(SetProp(*grid, "leaf_y", 2.0));
  ASSERT_TRUE(SetProp(*grid, "leaf_z", 2.0));

  auto writer = MakeNode("pcl.io.writer");
  ASSERT_TRUE(SetProp(*writer, "path", output_path.string()));
  ASSERT_TRUE(SetProp(*writer, "input_type", 0));

  tg::Controller controller;
  auto graph = controller.createGraph("run");
  auto start = std::make_shared<tg::StartNode>();
  graph->addNode(start);
  graph->addNode(reader);
  graph->addNode(grid);
  graph->addNode(writer);
  ASSERT_TRUE(graph->connect(reader->outputPort(0), grid->inputPort(0)));
  ASSERT_TRUE(graph->connect(grid->outputPort(0), writer->inputPort(0)));
  ASSERT_TRUE(graph->connectControl(start, reader));
  ASSERT_TRUE(graph->connectControl(reader, grid));
  ASSERT_TRUE(graph->connectControl(grid, writer));

  controller.run(*graph);
  EXPECT_TRUE(std::filesystem::exists(output_path));
}

TEST_F(NodesTest, LoadsDemoProject) {
  const std::filesystem::path source_root = PCLGRAPH_SOURCE_DIR;
  const std::filesystem::path source_project =
      source_root / "examples" / "ui" / "projects" / "demo";
  const std::filesystem::path project = dir_ / "demo";
  std::error_code error;
  std::filesystem::copy(source_project, project,
                        std::filesystem::copy_options::recursive, error);
  ASSERT_FALSE(error) << error.message();
  ASSERT_TRUE(WriteXyzPcd(project / "source.pcd"));
  ASSERT_TRUE(WriteXyzPcd(project / "target.pcd"));

  tg::Controller controller;
  pg::RegisterPclNodes(controller);
  ASSERT_TRUE(controller.openProject(project));
  ASSERT_EQ(controller.getGraphs().size(), 5u);
  const auto& graph = controller.getGraphs().front();
  // The legacy project has no Start node; the loader adds one and connects the
  // two control roots, so the graph ends up with one extra node and two edges.
  EXPECT_EQ(graph->getNodes().size(), 17u);
  EXPECT_EQ(graph->remark().rfind("先用 FPFH", 0), 0u);

  std::size_t incoming_count = 0;
  bool found_grid = false;
  bool found_convert = false;
  bool found_source_reader = false;
  for (const auto& node : graph->getNodes()) {
    incoming_count += node->incoming().size();
    if (node->getName() == "Source Reader") {
      found_source_reader = true;
      EXPECT_EQ(node->remark(),
                "Demo source cloud: chef.pcd normalized to a 1 m extent.");
    }
    if (node->typeId() == "pcl.filter.voxel_grid") {
      found_grid = true;
      const auto parts = node->getProperties();
      const auto property = std::find_if(
          parts.begin(), parts.end(),
          [](const auto& item) { return item->name == "leaf_x"; });
      ASSERT_NE(property, parts.end());
      EXPECT_DOUBLE_EQ(std::get<double>((*property)->value), 0.02);
    }
    if (node->typeId() == "pcl.tool.convert") {
      found_convert = true;
      const auto parts = node->getProperties();
      const auto input_type = std::find_if(
          parts.begin(), parts.end(),
          [](const auto& item) { return item->name == "input_type"; });
      const auto output_type = std::find_if(
          parts.begin(), parts.end(),
          [](const auto& item) { return item->name == "output_type"; });
      ASSERT_NE(input_type, parts.end());
      ASSERT_NE(output_type, parts.end());
      EXPECT_EQ(std::get<int>((*input_type)->value), 9);
      EXPECT_EQ(std::get<int>((*output_type)->value), 18);
    }
  }
  EXPECT_TRUE(found_grid);
  EXPECT_TRUE(found_convert);
  EXPECT_TRUE(found_source_reader);
  EXPECT_EQ(incoming_count, 21u);
  EXPECT_EQ(graph->controlEdges().size(), 23u);
}

}  // namespace
