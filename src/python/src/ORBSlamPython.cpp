#define PY_ARRAY_UNIQUE_SYMBOL pbcvt_ARRAY_API
#include <opencv2/core/core.hpp>
#include <pyboostcvconverter/pyboostcvconverter.hpp>
#include <ORB_SLAM3/KeyFrame.h>
#include <ORB_SLAM3/Converter.h>
#include <ORB_SLAM3/Tracking.h>
#include <ORB_SLAM3/MapPoint.h>
#include <ORB_SLAM3/Map.h>
#include <ORB_SLAM3/Atlas.h>
#include <map>
#include <stdexcept>
#include "ORBSlamPython.h"
#if PY_VERSION_HEX >= 0x03000000
#define NUMPY_IMPORT_ARRAY_RETVAL NULL
#else
#define NUMPY_IMPORT_ARRAY_RETVAL
#endif

#if (PY_VERSION_HEX >= 0x03000000)
static void *init_ar()
{
#else
static void init_ar()
{
#endif
    Py_Initialize();
    import_array();
    return NUMPY_IMPORT_ARRAY_RETVAL;
}

BOOST_PYTHON_MODULE(orbslam3)
{
    init_ar();
    boost::python::numpy::initialize();
    boost::python::to_python_converter<cv::Mat, pbcvt::matToNDArrayBoostConverter>();
    pbcvt::matFromNDArrayBoostConverter();

    boost::python::enum_<ORB_SLAM3::Tracking::eTrackingState>("TrackingState")
        .value("SYSTEM_NOT_READY", ORB_SLAM3::Tracking::eTrackingState::SYSTEM_NOT_READY)
        .value("NO_IMAGES_YET", ORB_SLAM3::Tracking::eTrackingState::NO_IMAGES_YET)
        .value("NOT_INITIALIZED", ORB_SLAM3::Tracking::eTrackingState::NOT_INITIALIZED)
        .value("OK", ORB_SLAM3::Tracking::eTrackingState::OK)
        .value("LOST", ORB_SLAM3::Tracking::eTrackingState::LOST);

    boost::python::enum_<ORB_SLAM3::System::eSensor>("Sensor")
        .value("MONOCULAR", ORB_SLAM3::System::eSensor::MONOCULAR)
        .value("STEREO", ORB_SLAM3::System::eSensor::STEREO)
        .value("RGBD", ORB_SLAM3::System::eSensor::RGBD)
        .value("IMU_MONOCULAR", ORB_SLAM3::System::eSensor::IMU_MONOCULAR)
        .value("IMU_STEREO", ORB_SLAM3::System::eSensor::IMU_STEREO);

    boost::python::class_<ORBSlamPython, boost::noncopyable>("System", boost::python::init<const char *, const char *, boost::python::optional<ORB_SLAM3::System::eSensor>>())
        .def(boost::python::init<std::string, std::string, boost::python::optional<ORB_SLAM3::System::eSensor>>())
        // Lifecycle
        .def("initialize", &ORBSlamPython::initialize)
        .def("shutdown", &ORBSlamPython::shutdown)
        .def("reset", &ORBSlamPython::reset)
        .def("activateSLAM", &ORBSlamPython::activateSLAMTraking)
        .def("deactivateSLAM", &ORBSlamPython::deactivateSLAMTraking)
        // Processing
        .def("load_and_process_mono", &ORBSlamPython::loadAndProcessMono)
        .def("process_image_mono", &ORBSlamPython::processMono)
        .def("load_and_process_imu_mono", &ORBSlamPython::loadAndProcessImuMono)
        .def("process_image_imu_mono", &ORBSlamPython::processImuMono)
        .def("load_and_process_stereo", &ORBSlamPython::loadAndProcessStereo)
        .def("process_image_stereo", &ORBSlamPython::processStereo)
        .def("load_and_process_imu_stereo", &ORBSlamPython::loadAndProcessImuStereo)
        .def("process_image_imu_stereo", &ORBSlamPython::processImuStereo)
        .def("load_and_process_rgbd", &ORBSlamPython::loadAndProcessRGBD)
        .def("process_image_rgbd", &ORBSlamPython::processRGBD)
        // Point cloud information
        .def("get_current_points", &ORBSlamPython::getCurrentPoints)
        .def("get_keyframe_points", &ORBSlamPython::getKeyframePoints)
        .def("get_trajectory_points", &ORBSlamPython::getTrajectoryPoints)
        .def("get_trajectory_points_with_map", &ORBSlamPython::getTrajectoryPointsWithMap)
        .def("get_tracked_mappoints", &ORBSlamPython::getTrackedMappoints)
        // Map information
        .def("get_map_count", &ORBSlamPython::getMapCount)
        .def("get_current_map_id", &ORBSlamPython::getCurrentMapId)
        .def("get_recently_lost_seconds", &ORBSlamPython::getRecentlyLostSeconds)
        .def("get_gyro_aid_enabled", &ORBSlamPython::getGyroAidEnabled)
        .def("get_gyro_aided_frames", &ORBSlamPython::getGyroAidedFrames)
        .def("get_current_map_points", &ORBSlamPython::getCurrentMapPoints)
        // Meta data
        .def("is_running", &ORBSlamPython::isRunning)
        .def("get_tracking_state", &ORBSlamPython::getTrackingState)
        .def("get_num_features", &ORBSlamPython::getNumFeatures)
        .def("get_num_matched_features", &ORBSlamPython::getNumMatches)
        .def("get_last_init_detections", &ORBSlamPython::getLastInitDetections)
        .def("get_last_init_raw_matches", &ORBSlamPython::getLastInitRawMatches)
        .def("get_last_init_inlier_matches", &ORBSlamPython::getLastInitInlierMatches)
        .def("get_camera_matrix", &ORBSlamPython::getCameraMatrix)
        .def("get_dist_coef", &ORBSlamPython::getDistCoeff)
        // Settings
        .def("set_mode", &ORBSlamPython::setMode)
        .def("set_use_viewer", &ORBSlamPython::setUseViewer)
        .def("save_settings", &ORBSlamPython::saveSettings)
        .def("load_settings", &ORBSlamPython::loadSettings)
        .def("save_settings_file", &ORBSlamPython::saveSettingsFile)
        .staticmethod("save_settings_file")
        .def("load_settings_file", &ORBSlamPython::loadSettingsFile)
        .staticmethod("load_settings_file");
}

ORBSlamPython::ORBSlamPython(std::string vocabFile, std::string settingsFile, ORB_SLAM3::System::eSensor sensorMode)
    : vocabluaryFile(vocabFile),
      settingsFile(settingsFile),
      sensorMode(sensorMode),
      system(nullptr),
      bUseViewer(false),
      bUseRGB(true)
{
}

ORBSlamPython::ORBSlamPython(const char *vocabFile, const char *settingsFile, ORB_SLAM3::System::eSensor sensorMode)
    : vocabluaryFile(vocabFile),
      settingsFile(settingsFile),
      sensorMode(sensorMode),
      system(nullptr),
      bUseViewer(false),
      bUseRGB(true)
{
}

ORBSlamPython::~ORBSlamPython()
{
}

bool ORBSlamPython::initialize()
{
    system = std::make_shared<ORB_SLAM3::System>(vocabluaryFile, settingsFile, sensorMode, bUseViewer);
    return true;
}

bool ORBSlamPython::isRunning()
{
    return system != nullptr;
}

void ORBSlamPython::reset()
{
    if (system)
    {
        system->Reset();
    }
}

PyObject *ORBSlamPython::loadAndProcessMono(std::string imageFile, double timestamp)
{
    cv::Mat matrix = cv::Mat::zeros(4,4, CV_32FC1);
    if (!system)
    {
        return pbcvt::fromMatToNDArray(matrix);
    }
    cv::Mat im = cv::imread(imageFile, cv::IMREAD_COLOR);
    if (bUseRGB)
    {
        cv::cvtColor(im, im, cv::COLOR_BGR2RGB);
    }
    return this->processMono(im, timestamp, imageFile);
}
// helper function to convert ndarray to vector<ORB_SLAM3::IMU::Point>
// (layout and units: see its definition)
vector<ORB_SLAM3::IMU::Point> convertImuFromNDArray(boost::python::numpy::ndarray imu);

PyObject *ORBSlamPython::processMono(cv::Mat image, double timestamp, std::string imageFile)
{
    cv::Mat matrix = cv::Mat::zeros(4,4, CV_32FC1);
    
    if (system && image.data){

        cv::Mat pose;
        Sophus::SE3f sophusPose;
        // Release the GIL for the actual tracking call. TrackMonocular() spends
        // 200-450ms in pure C++/OpenCV/Eigen work (feature extraction, matching,
        // pose estimation, plus waiting on LocalMapping/LoopClosing's own mutexes)
        // and never touches a Python object -- but Boost.Python holds the GIL for
        // the whole call unless told otherwise, which froze every other Python
        // thread (in nano-explorer's case, the teleop arrow-key reader) solid for
        // that entire window. Py_BEGIN_ALLOW_THREADS/Py_END_ALLOW_THREADS are the
        // standard CPython C-API macros for this -- pbcvt::PyAllowThreads (used by
        // ERRWRAP2 elsewhere in this codebase) does the same thing but is only
        // forward-declared in pyboostcvconverter.hpp, with its actual definition
        // private to pyboost_cv4_converter.cpp's own translation unit, so it's an
        // incomplete type here. `image`'s pixel data stays valid throughout
        // regardless, since it's a zero-copy alias into the caller's numpy array,
        // kept alive by the calling Python frame, which is blocked on this call.
        Py_BEGIN_ALLOW_THREADS
        sophusPose = system->TrackMonocular(image, timestamp, vector<ORB_SLAM3::IMU::Point>(), imageFile);
        pose = ORB_SLAM3::Converter::toCvMat(sophusPose.matrix());
        Py_END_ALLOW_THREADS
        if (pose.rows * pose.cols > 0){
            return pbcvt::fromMatToNDArray(pose);
        }
    }
    return pbcvt::fromMatToNDArray(matrix);
}

PyObject *ORBSlamPython::loadAndProcessImuMono(std::string imageFile, double timestamp, boost::python::numpy::ndarray imu)
{

    cv::Mat matrix = cv::Mat::zeros(4,4, CV_32FC1);
    if (!system)
    {
        return pbcvt::fromMatToNDArray(matrix);
    }
    cv::Mat im = cv::imread(imageFile, cv::IMREAD_COLOR);
    if (bUseRGB)
    {
        cv::cvtColor(im, im, cv::COLOR_BGR2RGB);
    }
    return this->processImuMono(im, timestamp, imageFile, imu);
}

PyObject *ORBSlamPython::processImuMono(cv::Mat image, double timestamp, std::string imageFile, boost::python::numpy::ndarray imu)
{
    cv::Mat matrix = cv::Mat::zeros(4,4, CV_32FC1);
    
    if (system && image.data){

        // Convert while holding the GIL (reads the numpy array), then release
        // it for tracking, as in processMono(). In MONOCULAR mode with the
        // fork's gyro aid (GyroAid.Enabled) the samples feed the gyro-aided
        // motion model; in IMU_MONOCULAR, the IMU preintegration.
        vector<ORB_SLAM3::IMU::Point> vImuMeas = convertImuFromNDArray(imu);
        Sophus::SE3f sophusPose;
        cv::Mat pose;
        Py_BEGIN_ALLOW_THREADS
        sophusPose = system->TrackMonocular(image, timestamp, vImuMeas, imageFile);
        pose = ORB_SLAM3::Converter::toCvMat(sophusPose.matrix());
        Py_END_ALLOW_THREADS
        if (pose.rows * pose.cols > 0){
            return pbcvt::fromMatToNDArray(pose);
        }
    }
    return pbcvt::fromMatToNDArray(matrix);
}

PyObject *ORBSlamPython::loadAndProcessStereo(std::string leftImageFile, std::string rightImageFile, double timestamp)
{
    cv::Mat matrix = cv::Mat::zeros(4,4, CV_32FC1);
    if (!system)
    {
        return pbcvt::fromMatToNDArray(matrix);
    }
    cv::Mat leftImage = cv::imread(leftImageFile, cv::IMREAD_COLOR);
    cv::Mat rightImage = cv::imread(rightImageFile, cv::IMREAD_COLOR);
    if (bUseRGB)
    {
        cv::cvtColor(leftImage, leftImage, cv::COLOR_BGR2RGB);
        cv::cvtColor(rightImage, rightImage, cv::COLOR_BGR2RGB);
    }
    return this->processStereo(leftImage, rightImage, timestamp);
}

PyObject *ORBSlamPython::processStereo(cv::Mat leftImage, cv::Mat rightImage, double timestamp)
{
    cv::Mat matrix = cv::Mat::zeros(4,4, CV_32FC1);
    
    if (system && leftImage.data && rightImage.data)
    {
        Sophus::SE3f sophusPose = system->TrackStereo(leftImage, rightImage, timestamp);
        cv::Mat pose = ORB_SLAM3::Converter::toCvMat(sophusPose.matrix());
        if (pose.rows * pose.cols > 0){
            return pbcvt::fromMatToNDArray(pose);
        }
    }
    return pbcvt::fromMatToNDArray(matrix);
}

PyObject *ORBSlamPython::loadAndProcessImuStereo(std::string leftImageFile, std::string rightImageFile, double timestamp, boost::python::numpy::ndarray imu)
{
    cv::Mat matrix = cv::Mat::zeros(4,4, CV_32FC1);
    
    if (!system)
    {
        return pbcvt::fromMatToNDArray(matrix);
    }
    cv::Mat leftImage = cv::imread(leftImageFile, cv::IMREAD_COLOR);
    cv::Mat rightImage = cv::imread(rightImageFile, cv::IMREAD_COLOR);
    if (bUseRGB)
    {
        cv::cvtColor(leftImage, leftImage, cv::COLOR_BGR2RGB);
        cv::cvtColor(rightImage, rightImage, cv::COLOR_BGR2RGB);
    }
    return this->processImuStereo(leftImage, rightImage, timestamp, imu);
}

PyObject *ORBSlamPython::processImuStereo(cv::Mat leftImage, cv::Mat rightImage, double timestamp, boost::python::numpy::ndarray imu)
{
    cv::Mat matrix = cv::Mat::zeros(4,4, CV_32FC1);
    
    if (system && leftImage.data && rightImage.data)
    {
        vector<ORB_SLAM3::IMU::Point> vImuMeas = convertImuFromNDArray(imu);
        Sophus::SE3f sophusPose = system->TrackStereo(leftImage, rightImage, timestamp, vImuMeas);
        cv::Mat pose = ORB_SLAM3::Converter::toCvMat(sophusPose.matrix());
        if (pose.rows * pose.cols > 0){
            return pbcvt::fromMatToNDArray(pose);
        }
    }
    return pbcvt::fromMatToNDArray(matrix);
}

PyObject *ORBSlamPython::loadAndProcessRGBD(std::string imageFile, std::string depthImageFile, double timestamp)
{
    cv::Mat matrix = cv::Mat::zeros(4,4, CV_32FC1);
    if (!system)
    {
        return pbcvt::fromMatToNDArray(matrix);
    }
    cv::Mat im = cv::imread(imageFile, cv::IMREAD_COLOR);
    if (bUseRGB)
    {
        cv::cvtColor(im, im, cv::COLOR_BGR2RGB);
    }
    cv::Mat imDepth = cv::imread(depthImageFile, cv::IMREAD_UNCHANGED);
    return this->processRGBD(im, imDepth, timestamp);
}

PyObject *ORBSlamPython::processRGBD(cv::Mat image, cv::Mat depthImage, double timestamp)
{
    cv::Mat matrix = cv::Mat::zeros(4,4, CV_32FC1);
    if (system && image.data && depthImage.data)
    {
        Sophus::SE3f sophusPose = system->TrackRGBD(image, depthImage, timestamp);
        cv::Mat pose = ORB_SLAM3::Converter::toCvMat(sophusPose.matrix());
        if (pose.rows * pose.cols > 0){
            return pbcvt::fromMatToNDArray(pose);
        }
    }
    return pbcvt::fromMatToNDArray(matrix);
}

void ORBSlamPython::shutdown()
{
    if (system)
    {
        system->Shutdown();
        system.reset();
    }
}

void ORBSlamPython::activateSLAMTraking()
{
    if (system)
    {
        system->ActivateLocalizationMode();
    }
}

void ORBSlamPython::deactivateSLAMTraking()
{
    if (system)
    {
        system->DeactivateLocalizationMode();
    }
}

ORB_SLAM3::Tracking::eTrackingState ORBSlamPython::getTrackingState() const
{
    /*
    // Tracking states
    enum eTrackingState{
        SYSTEM_NOT_READY=-1,
        NO_IMAGES_YET=0,
        NOT_INITIALIZED=1,
        OK=2,
        RECENTLY_LOST=3,
        LOST=4,
        OK_KLT=5
    };
    */
    if (system)
    {
        return static_cast<ORB_SLAM3::Tracking::eTrackingState>(system->GetTrackingState());
    }
    return ORB_SLAM3::Tracking::eTrackingState::SYSTEM_NOT_READY;
}

unsigned int ORBSlamPython::getNumFeatures() const
{
    if (system)
    {
        return system->GetTracker()->mCurrentFrame.mvKeys.size();
    }
    return 0;
}

unsigned int ORBSlamPython::getNumMatches() const
{
    if (system)
    {
        // This code is based on the display code in FrameDrawer.cc, with a little extra safety logic to check the length of the vectors.
        ORB_SLAM3::Tracking *pTracker = system->GetTracker();
        unsigned int matches = 0;
        unsigned int num = pTracker->mCurrentFrame.mvKeys.size();
        if (pTracker->mCurrentFrame.mvpMapPoints.size() < num)
        {
            num = pTracker->mCurrentFrame.mvpMapPoints.size();
        }
        if (pTracker->mCurrentFrame.mvbOutlier.size() < num)
        {
            num = pTracker->mCurrentFrame.mvbOutlier.size();
        }
        for (unsigned int i = 0; i < num; ++i)
        {
            std::shared_ptr<ORB_SLAM3::MapPoint> pMP = pTracker->mCurrentFrame.mvpMapPoints[i];
            if (pMP && !pTracker->mCurrentFrame.mvbOutlier[i] && pMP->Observations() > 0)
            {
                ++matches;
            }
        }
        return matches;
    }
    return 0;
}

int ORBSlamPython::getLastInitDetections() const
{
    if (system)
    {
        return system->GetLastInitDetections();
    }
    return -1;
}

int ORBSlamPython::getLastInitRawMatches() const
{
    if (system)
    {
        return system->GetLastInitRawMatches();
    }
    return -1;
}

int ORBSlamPython::getLastInitInlierMatches() const
{
    if (system)
    {
        return system->GetLastInitInlierMatches();
    }
    return -1;
}

boost::python::list ORBSlamPython::getKeyframePoints() const
{
    if (!system)
    {
        return boost::python::list();
    }

    // This is copied from the ORB_SLAM3 System.SaveKeyFrameTrajectoryTUM function, with some changes to output a python tuple.
    vector<std::shared_ptr<ORB_SLAM3::KeyFrame> > vpKFs = system->GetKeyFrames();
    std::sort(vpKFs.begin(), vpKFs.end(), ORB_SLAM3::KeyFrame::lId);

    // Transform all keyframes so that the first keyframe is at the origin.
    // After a loop closure the first keyframe might not be at the origin.
    //cv::Mat Two = vpKFs[0]->GetPoseInverse();

    boost::python::list trajectory;

    for (size_t i = 0; i < vpKFs.size(); i++)
    {
        std::shared_ptr<ORB_SLAM3::KeyFrame> pKF = vpKFs[i];

        // pKF->SetPose(pKF->GetPose()*Two);

        if (pKF->isBad())
            continue;

        // Convert from Sophus::SE3f to cv::Mat
        cv::Mat r = ORB_SLAM3::Converter::toCvMat(pKF->GetRotation());

        cv::Mat R = r.t();
        cv::Mat t = ORB_SLAM3::Converter::toCvMat(pKF->GetCameraCenter());
        PyObject *Rarr = pbcvt::fromMatToNDArray(R);
        PyObject *Tarr = pbcvt::fromMatToNDArray(t);
        trajectory.append(boost::python::make_tuple(
            pKF->mTimeStamp,
            boost::python::handle<>(Rarr),
            boost::python::handle<>(Tarr)));
    }

    return trajectory;
}

boost::python::list ORBSlamPython::getTrackedMappoints() const
{
    if (!system)
    {
        return boost::python::list();
    }

    // This is copied from the ORB_SLAM3 System.SaveTrajectoryKITTI function, with some changes to output a python tuple.
    vector<std::shared_ptr<ORB_SLAM3::MapPoint> > Mps = system->GetTrackedMapPoints();

    boost::python::list map_points;
    for (size_t i = 0; i < Mps.size(); i++)
    {
        if (Mps[i] != NULL)
        {
            cv::Mat wp = ORB_SLAM3::Converter::toCvMat(Mps[i]->GetWorldPos());
            map_points.append(boost::python::make_tuple(
                wp.at<float>(0, 0),
                wp.at<float>(1, 0),
                wp.at<float>(2, 0)));
        }
    }

    return map_points;
}

boost::python::list ORBSlamPython::getCurrentPoints() const
{
    if (system)
    {

        ORB_SLAM3::Tracking *pTracker = system->GetTracker();
        boost::python::list map_points;
        unsigned int num = pTracker->mCurrentFrame.mvKeys.size();
        vector<cv::KeyPoint> Kps = pTracker->mCurrentFrame.mvKeysUn;
        if (pTracker->mCurrentFrame.mvpMapPoints.size() < num)
        {
            num = pTracker->mCurrentFrame.mvpMapPoints.size();
        }
        if (pTracker->mCurrentFrame.mvbOutlier.size() < num)
        {
            num = pTracker->mCurrentFrame.mvbOutlier.size();
        }
        for (unsigned int i = 0; i < num; ++i)
        {
            std::shared_ptr<ORB_SLAM3::MapPoint> pMP = pTracker->mCurrentFrame.mvpMapPoints[i];
            if (pMP && !pTracker->mCurrentFrame.mvbOutlier[i] && pMP->Observations() > 0)
            {
                cv::Mat wp = ORB_SLAM3::Converter::toCvMat(pMP->GetWorldPos());
                map_points.append(boost::python::make_tuple(
                    boost::python::make_tuple(
                        wp.at<float>(0, 0),
                        wp.at<float>(1, 0),
                        wp.at<float>(2, 0)),
                    boost::python::make_tuple(
                        Kps[i].pt.x,
                        Kps[i].pt.y)));
            }
        }
        return map_points;
    }
    return boost::python::list();
}

PyObject *ORBSlamPython::getCameraMatrix() const
{
    cv::Mat matrix = cv::Mat::zeros(3,3, CV_32FC1);

    if (system)
    {

        ORB_SLAM3::Tracking *pTracker = system->GetTracker();
        /* cv::Mat cm = pTracker->mCurrentFrame.mK; */
        cv::Mat cm = pTracker->mK;
        return pbcvt::fromMatToNDArray(cm);
    }
    return pbcvt::fromMatToNDArray(matrix);
}

boost::python::tuple ORBSlamPython::getDistCoeff() const
{
    if (system)
    {

        ORB_SLAM3::Tracking *pTracker = system->GetTracker();
        cv::Mat dist = pTracker->mCurrentFrame.mDistCoef;
        return boost::python::make_tuple(
            dist.at<float>(0),
            dist.at<float>(1),
            dist.at<float>(2),
            dist.at<float>(3));
    }
    return boost::python::make_tuple();
}

boost::python::list ORBSlamPython::getTrajectoryPoints() const
{
    return trajectoryList(false);
}

boost::python::list ORBSlamPython::getTrajectoryPointsWithMap() const
{
    return trajectoryList(true);
}

boost::python::list ORBSlamPython::trajectoryList(bool withMapId) const
{
    if (!system)
    {
        return boost::python::list();
    }

    // This is adapted from the ORB_SLAM3 System.SaveTrajectoryKITTI function, with some changes to output a python tuple.
    //
    // nano-explorer: poses are expressed relative to the origin keyframe of the
    // map their reference keyframe belongs to. Each map in the atlas has its own
    // world frame, so the origin has to be per map (upstream SaveTrajectory* use
    // one origin because they only save the current map). This also replaces a
    // version where the origin matrix was declared a second time inside an if
    // block, so the normalization never took effect.
    std::map<ORB_SLAM3::Map *, cv::Mat> mapOrigins;
    auto originOf = [&mapOrigins](ORB_SLAM3::Map *pMap) -> cv::Mat {
        auto it = mapOrigins.find(pMap);
        if (it != mapOrigins.end())
        {
            return it->second;
        }
        cv::Mat Two = cv::Mat::eye(4, 4, CV_32F);
        if (pMap)
        {
            std::shared_ptr<ORB_SLAM3::KeyFrame> pOrigin = pMap->GetOriginKF();
            if (pOrigin && !pOrigin->isBad())
            {
                Two = ORB_SLAM3::Converter::toCvMat(pOrigin->GetPoseInverse().matrix());
            }
        }
        mapOrigins[pMap] = Two;
        return Two;
    };

    boost::python::list trajectory;

    // Frame pose is stored relative to its reference keyframe (which is optimized by BA and pose graph).
    // We need to get first the keyframe pose and then concatenate the relative transformation.
    // Frames not localized (tracking failure) are not saved.

    // For each frame we have a reference keyframe (lRit), the timestamp (lT) and a flag
    // which is true when tracking failed (lbL).
    std::list<std::shared_ptr<ORB_SLAM3::KeyFrame> >::iterator lRit = system->GetTracker()->mlpReferences.begin();
    std::list<double>::iterator lT = system->GetTracker()->mlFrameTimes.begin();
    for (std::list<Sophus::SE3f>::iterator lit = system->GetTracker()->mlRelativeFramePoses.begin(), lend = system->GetTracker()->mlRelativeFramePoses.end(); lit != lend; lit++, lRit++, lT++)
    {
        std::shared_ptr<ORB_SLAM3::KeyFrame> pKF = *lRit;

        cv::Mat Trw = cv::Mat::eye(4, 4, CV_32F);

        while (pKF != NULL && pKF->isBad())
        {
            std::shared_ptr<ORB_SLAM3::KeyFrame> pKFParent;

            Trw = Trw * ORB_SLAM3::Converter::toCvMat(pKF->mTcp.matrix());
            pKFParent = pKF->GetParent();
            if (pKFParent == pKF)
            {
                // We've found a frame that is it's own parent, presumably a root or something. Break out
                break;
            }
            else
            {
                pKF = pKFParent;
            }
        }
        if (pKF != NULL && !pKF->isBad())
        {
            ORB_SLAM3::Map *pMap = pKF->GetMap();
            Trw = Trw * ORB_SLAM3::Converter::toCvMat(pKF->GetPose().matrix()) * originOf(pMap);

            cv::Mat Tcw = ORB_SLAM3::Converter::toCvMat((*lit).matrix()) * Trw;
            PyObject *ndarr = pbcvt::fromMatToNDArray(Tcw);
            if (withMapId)
            {
                long mapId = pMap ? static_cast<long>(pMap->GetId()) : -1L;
                trajectory.append(boost::python::make_tuple(
                    *lT,
                    boost::python::handle<>(ndarr),
                    mapId));
            }
            else
            {
                trajectory.append(boost::python::make_tuple(
                    *lT,
                    boost::python::handle<>(ndarr)));
            }
        }
    }

    return trajectory;
}

unsigned int ORBSlamPython::getMapCount() const
{
    if (system)
    {
        return system->GetAtlas()->CountMaps();
    }
    return -1;
}

long ORBSlamPython::getCurrentMapId() const
{
    if (system && system->GetAtlas()->GetCurrentMap())
    {
        return static_cast<long>(system->GetAtlas()->GetCurrentMap()->GetId());
    }
    return -1;
}

float ORBSlamPython::getRecentlyLostSeconds() const
{
    if (system)
    {
        return system->GetTracker()->GetRecentlyLostMonoSeconds();
    }
    return -1.0f;
}

bool ORBSlamPython::getGyroAidEnabled() const
{
    return system && system->GetTracker()->GetGyroAidEnabled();
}

unsigned long ORBSlamPython::getGyroAidedFrames() const
{
    return system ? system->GetTracker()->GetGyroAidedFrames() : 0;
}

boost::python::list ORBSlamPython::getCurrentMapPoints() const
{
    if (!system)
    {
        return boost::python::list();
    }

    // This is copied from the ORB_SLAM3 System.SaveTrajectoryKITTI function, with some changes to output a python tuple.
    ORB_SLAM3::Atlas *mpAtlas = system->GetAtlas();
    vector<std::shared_ptr<ORB_SLAM3::MapPoint> > Mps = mpAtlas->GetAllMapPoints();

    boost::python::list map_points;
    for (size_t i = 0; i < Mps.size(); i++)
    {
        if (Mps[i] != NULL)
        {
            cv::Mat wp = ORB_SLAM3::Converter::toCvMat(Mps[i]->GetWorldPos());
            map_points.append(boost::python::make_tuple(
                wp.at<float>(0, 0),
                wp.at<float>(1, 0),
                wp.at<float>(2, 0)));
        }
    }

    return map_points;
}


void ORBSlamPython::setMode(ORB_SLAM3::System::eSensor mode)
{
    sensorMode = mode;
}

void ORBSlamPython::setUseViewer(bool useViewer)
{
    bUseViewer = useViewer;
}

void ORBSlamPython::setRGBMode(bool rgb)
{
    bUseRGB = rgb;
}

bool ORBSlamPython::saveSettings(boost::python::dict settings) const
{
    return ORBSlamPython::saveSettingsFile(settings, settingsFile);
}

boost::python::dict ORBSlamPython::loadSettings() const
{
    return ORBSlamPython::loadSettingsFile(settingsFile);
}

bool ORBSlamPython::saveSettingsFile(boost::python::dict settings, std::string settingsFilename)
{
    cv::FileStorage fs(settingsFilename.c_str(), cv::FileStorage::WRITE);

    boost::python::list keys = settings.keys();
    for (int index = 0; index < boost::python::len(keys); ++index)
    {
        boost::python::extract<std::string> extractedKey(keys[index]);
        if (!extractedKey.check())
        {
            continue;
        }
        std::string key = extractedKey;

        boost::python::extract<int> intValue(settings[key]);
        if (intValue.check())
        {
            fs << key << int(intValue);
            continue;
        }

        boost::python::extract<float> floatValue(settings[key]);
        if (floatValue.check())
        {
            fs << key << float(floatValue);
            continue;
        }

        boost::python::extract<std::string> stringValue(settings[key]);
        if (stringValue.check())
        {
            fs << key << std::string(stringValue);
            continue;
        }
    }

    return true;
}

// Helpers for reading cv::FileNode objects into python objects.
boost::python::list readSequence(cv::FileNode fn, int depth = 10);
boost::python::dict readMap(cv::FileNode fn, int depth = 10);

boost::python::dict ORBSlamPython::loadSettingsFile(std::string settingsFilename)
{
    cv::FileStorage fs(settingsFilename.c_str(), cv::FileStorage::READ);
    cv::FileNode root = fs.root();
    if (root.isMap())
    {
        return readMap(root);
    }
    else if (root.isSeq())
    {
        boost::python::dict settings;
        settings["root"] = readSequence(root);
        return settings;
    }
    return boost::python::dict();
}

// ----------- HELPER DEFINITIONS -----------
boost::python::dict readMap(cv::FileNode fn, int depth)
{
    boost::python::dict map;
    if (fn.isMap())
    {
        cv::FileNodeIterator it = fn.begin(), itEnd = fn.end();
        for (; it != itEnd; ++it)
        {
            cv::FileNode item = *it;
            std::string key = item.name();

            if (item.isNone())
            {
                map[key] = boost::python::object();
            }
            else if (item.isInt())
            {
                map[key] = int(item);
            }
            else if (item.isString())
            {
                map[key] = std::string(item);
            }
            else if (item.isReal())
            {
                map[key] = float(item);
            }
            else if (item.isSeq() && depth > 0)
            {
                map[key] = readSequence(item, depth - 1);
            }
            else if (item.isMap() && depth > 0)
            {
                map[key] = readMap(item, depth - 1); // Depth-limited recursive call to read inner maps
            }
        }
    }
    return map;
}

boost::python::list readSequence(cv::FileNode fn, int depth)
{
    boost::python::list sequence;
    if (fn.isSeq())
    {
        cv::FileNodeIterator it = fn.begin(), itEnd = fn.end();
        for (; it != itEnd; ++it)
        {
            cv::FileNode item = *it;

            if (item.isNone())
            {
                sequence.append(boost::python::object());
            }
            else if (item.isInt())
            {
                sequence.append(int(item));
            }
            else if (item.isString())
            {
                sequence.append(std::string(item));
            }
            else if (item.isReal())
            {
                sequence.append(float(item));
            }
            else if (item.isSeq() && depth > 0)
            {
                sequence.append(readSequence(item, depth - 1)); // Depth-limited recursive call to read nested sequences
            }
            else if (item.isMap() && depth > 0)
            {
                sequence.append(readMap(item, depth - 1));
            }
        }
    }
    return sequence;
}

// IMU samples from Python: an N x 7 array, one row per sample, columns
// acc x, y, z [m/s^2], gyro x, y, z [rad/s], timestamp [s] (same clock as the
// image timestamps). Any numeric dtype: it is converted to float64 first.
// (The old version read the first six columns as float and the seventh as
// double from the same array, which can't both be right for one numpy dtype,
// and kept the timestamp in a float: ~2 min resolution at Unix-like times.)
// N = 0 (shape (0, 7) or an empty array) gives no samples.
vector<ORB_SLAM3::IMU::Point> convertImuFromNDArray(boost::python::numpy::ndarray imu)
{
    namespace np = boost::python::numpy;
    vector<ORB_SLAM3::IMU::Point> vImuMeas;
    if (imu.get_nd() == 1 && imu.shape(0) == 0)
        return vImuMeas;
    if (imu.get_nd() != 2 || imu.shape(1) != 7)
        throw std::invalid_argument("IMU array must be N x 7: acc xyz, gyro xyz, t [s]");
    np::ndarray values = imu.astype(np::dtype::get_builtin<double>());
    const char *data = values.get_data();
    Py_intptr_t const *strides = values.get_strides();
    const Py_intptr_t n = values.shape(0);
    vImuMeas.reserve(n);
    for (Py_intptr_t i = 0; i < n; i++)
    {
        double v[7];
        for (int j = 0; j < 7; j++)
            v[j] = *reinterpret_cast<double const *>(data + i * strides[0] + j * strides[1]);
        vImuMeas.push_back(ORB_SLAM3::IMU::Point(v[0], v[1], v[2], v[3], v[4], v[5], v[6]));
    }
    return vImuMeas;
}
