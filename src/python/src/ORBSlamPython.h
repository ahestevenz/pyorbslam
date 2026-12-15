#ifndef ORBSLAMPYTHON_H
#define ORBSLAMPYTHON_H

#include <memory>
#include <Python.h>
#include <boost/python.hpp>
#include <boost/python/numpy.hpp>
#include <ORB_SLAM3/System.h>
#include <ORB_SLAM3/Tracking.h>

class ORBSlamPython
{
public:
    ORBSlamPython(std::string vocabFile, std::string settingsFile,
                  ORB_SLAM3::System::eSensor sensorMode = ORB_SLAM3::System::eSensor::RGBD);
    ORBSlamPython(const char *vocabFile, const char *settingsFile,
                  ORB_SLAM3::System::eSensor sensorMode = ORB_SLAM3::System::eSensor::RGBD);
    ~ORBSlamPython();

    // Lifecycle
    bool initialize();
    void shutdown();
    void reset();
    void activateSLAMTraking();
    void deactivateSLAMTraking();
    // Processing
    PyObject *loadAndProcessMono(std::string imageFile, double timestamp);
    PyObject *processMono(cv::Mat image, double timestamp, std::string imageFile);
    PyObject *loadAndProcessStereo(std::string leftImageFile, std::string rightImageFile, double timestamp);
    PyObject *processStereo(cv::Mat leftImage, cv::Mat rightImage, double timestamp);
    PyObject *loadAndProcessImuMono(std::string imageFile, double timestamp, boost::python::numpy::ndarray imu);
    PyObject *processImuMono(cv::Mat image, double timestamp, std::string imageFile, boost::python::numpy::ndarray imu);
    PyObject *loadAndProcessImuStereo(std::string leftImageFile, std::string rightImageFile, double timestamp, boost::python::numpy::ndarray imu);
    PyObject *processImuStereo(cv::Mat leftImage, cv::Mat rightImage, double timestamp, boost::python::numpy::ndarray imu);
    PyObject *loadAndProcessRGBD(std::string imageFile, std::string depthImageFile, double timestamp);
    PyObject *processRGBD(cv::Mat image, cv::Mat depthImage, double timestamp);
    // Point cloud information
    boost::python::list getCurrentPoints() const;
    boost::python::list getKeyframePoints() const;
    boost::python::list getTrajectoryPoints() const;
    // nano-explorer: same as getTrajectoryPoints, plus the id of the map each
    // pose belongs to: (timestamp, Tcw, map_id). After a map merge, poses of
    // both maps report the surviving map's id.
    boost::python::list getTrajectoryPointsWithMap() const;
    boost::python::list getTrackedMappoints() const;
    // Map Information
    unsigned int getMapCount() const;
    // nano-explorer: id of the map the tracker is currently working in, -1 if none.
    long getCurrentMapId() const;
    // nano-explorer: effective monocular RECENTLY_LOST window in seconds
    // (System.RecentlyLostSeconds, default 3.0), -1 if not initialized.
    float getRecentlyLostSeconds() const;
    // nano-explorer: whether the fork's gyro-aided monocular motion model is on
    // (GyroAid.Enabled in the settings, MONOCULAR only), and how many frames so
    // far took their predicted rotation from the gyro. False / 0 if not
    // initialized.
    bool getGyroAidEnabled() const;
    unsigned long getGyroAidedFrames() const;
    boost::python::list getCurrentMapPoints() const;
    // Meta data
    bool isRunning();
    ORB_SLAM3::Tracking::eTrackingState getTrackingState() const;
    PyObject *getCameraMatrix() const;
    unsigned int getNumFeatures() const;
    unsigned int getNumMatches() const;
    // nano-explorer debug instrumentation: diagnostics for the most recent
    // monocular initialization attempt (see ORB_SLAM3::System::GetLastInit*).
    // -1 if that stage wasn't reached on the last processed frame.
    int getLastInitDetections() const;
    int getLastInitRawMatches() const;
    int getLastInitInlierMatches() const;
    boost::python::tuple getDistCoeff() const;
    // Settings
    bool saveSettings(boost::python::dict settings) const;
    boost::python::dict loadSettings() const;
    void setMode(ORB_SLAM3::System::eSensor mode);
    void setRGBMode(bool rgb);
    void setUseViewer(bool useViewer);

    static bool saveSettingsFile(boost::python::dict settings, std::string settingsFilename);
    static boost::python::dict loadSettingsFile(std::string settingsFilename);

private:
    boost::python::list trajectoryList(bool withMapId) const;

    std::string vocabluaryFile;
    std::string settingsFile;
    ORB_SLAM3::System::eSensor sensorMode;
    std::shared_ptr<ORB_SLAM3::System> system;
    bool bUseViewer;
    bool bUseRGB;
};

#endif // ORBSLAMPYTHON_H
