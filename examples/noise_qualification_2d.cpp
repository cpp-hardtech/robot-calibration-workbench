#include <calibration_workbench/analysis/noise_qualification.h>
#include <calibration_workbench/target_finders/opencv/target_finder.h>
#include <calibration_workbench/target_finders/opencv/utils.h>
#include <calibration_workbench/core/serialization.h>

#include <boost_plugin_loader/plugin_loader.hpp>
#include <iostream>
#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <yaml-cpp/yaml.h>

#if __has_include(<filesystem>)
#include <filesystem>
using path = std::filesystem::path;
#else
#include <experimental/filesystem>
using path = std::experimental::filesystem::path;
#endif

using namespace calibration_workbench;

std::string WINDOW = "window";

PnPNoiseStat run(const YAML::Node& config, const path& data_dir)
{
  // Load the target finder
  boost_plugin_loader::PluginLoader loader;
  loader.search_libraries.insert(loader.search_libraries.end(), CALIBRATION_WORKBENCH_PLUGIN_LIBRARIES);
  loader.search_libraries_env = CALIBRATION_WORKBENCH_SEARCH_LIBRARIES_ENV;

  auto target_finder_config = getMember<YAML::Node>(config, "target_finder");
  auto factory = loader.createInstance<TargetFinderFactoryOpenCV>(getMember<std::string>(target_finder_config, "type"));
  auto target_finder = factory->create(target_finder_config);

  // Load camera intrinsics
  auto camera = getMember<CameraIntrinsics>(config, "intrinsics");

  // Load an initial guess for the camera to target transformation
  auto camera_to_target_guess = getMember<Eigen::Isometry3d>(config, "camera_to_target_guess");

  // Load the data file which specifies the location of the images on which to perform the noise qualification
  auto data = getMember<YAML::Node>(config, "data");

#ifndef CALIBRATION_WORKBENCH_ENABLE_TESTING
  cv::namedWindow(WINDOW, cv::WINDOW_NORMAL);
#endif

  // Set up the noise qualification inputs
  std::vector<PnPProblem> problem_set;
  problem_set.reserve(data.size());
  for (std::size_t i = 0; i < data.size(); ++i)
  {
    // Each entry has an image path relative to the calibration file's directory.
    const auto img_path = data[i]["image"].as<std::string>();
    const cv::Mat image = readImageOpenCV((data_dir / img_path).string());

    // Find the observations in the image
    TargetFeatures2D target_features;
    try
    {
      target_features = target_finder->findTargetFeatures(image);
      if (target_features.empty())
        throw std::runtime_error("Failed to find any target features");
      std::cout << "Found " << target_features.size() << " target features" << std::endl;

#ifndef CALIBRATION_WORKBENCH_ENABLE_TESTING
      // Show the points we detected
      cv::imshow(WINDOW, target_finder->drawTargetFeatures(image, target_features));
      cv::waitKey();
#endif
    }
    catch (const std::runtime_error& ex)
    {
      std::cout << "Image " << i << ": '" << ex.what() << "'" << std::endl;
#ifndef CALIBRATION_WORKBENCH_ENABLE_TESTING
      cv::imshow(WINDOW, image);
      cv::waitKey();
#endif
      continue;
    }

    // Set up the PnP problem for this image
    PnPProblem problem;
    problem.intr = camera;
    problem.camera_to_target_guess = camera_to_target_guess;

    // Add the detected correspondences
    problem.correspondences = target_finder->target().createCorrespondences(target_features);

    problem_set.push_back(problem);
  }

  // Perform the noise qualification
  PnPNoiseStat result = qualifyNoise2D(problem_set);

  // Print the results
  Eigen::IOFormat fmt(4, 0, ",", "\n", "[", "]");
  std::cout << "Camera to Target Noise Results" << std::endl;
  std::cout << "Position mean (m): " << result.p_stat.mean.transpose().format(fmt) << std::endl;
  std::cout << "Position standard deviation (m): " << result.p_stat.stdev.transpose().format(fmt) << std::endl;
  std::cout << "Quaternion mean (qx, qy, qz, qw): " << result.q_stat.mean.coeffs().transpose().format(fmt) << std::endl;
  std::cout << "Quaternion standard deviation: " << result.q_stat.stdev << std::endl;

  return result;
}

PnPNoiseStat run(const path& calibration_file)
{
  return run(YAML::LoadFile(calibration_file.string()), calibration_file.parent_path());
}

#ifndef CALIBRATION_WORKBENCH_ENABLE_TESTING

int main(int argc, char** argv)
{
  try
  {
    const path calibration_file = path(EXAMPLE_DATA_DIR) / path("noise_qualification") / "cal_data.yaml";
    run(calibration_file);
    return 0;
  }
  catch (const std::exception& ex)
  {
    std::cerr << ex.what() << std::endl;
    return -1;
  }
}

#else

#include <gtest/gtest.h>

TEST(NoiseQualification, NoiseQualification2D)
{
  const path calibration_file = path(EXAMPLE_DATA_DIR) / path("noise_qualification") / "cal_data.yaml";

  PnPNoiseStat stats;
  ASSERT_NO_THROW(stats = run(calibration_file));

  ASSERT_LT(stats.p_stat.stdev.norm(), 0.0005);       // meters
  ASSERT_LT(stats.q_stat.stdev, 0.1 * M_PI / 180.0);  // radians
}

TEST(NoiseQualification, NoiseQualification2DUsesEveryFrame)
{
  const path data_dir = path(EXAMPLE_DATA_DIR) / "noise_qualification";
  YAML::Node config = YAML::LoadFile((data_dir / "cal_data.yaml").string());
  YAML::Node frames(YAML::NodeType::Sequence);
  frames[0]["image"] = "../test_set_10x10/images/0.png";
  frames[1]["image"] = "../test_set_10x10/images/1.png";
  config["data"] = frames;

  const PnPNoiseStat stats = run(config, data_dir);
  EXPECT_GT(stats.p_stat.stdev.norm(), 1e-6);  // meters
}

int main(int argc, char** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

#endif
