/*
 * Copyright (C) 2019 Open Source Robotics Foundation
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
*/

#include <QUrl>

#include "VideoRecorder.hh"

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/video_record.pb.h>

#include <iostream>
#include <string>

#include <gz/common/Console.hh>
#include <gz/common/Filesystem.hh>
#include <gz/common/Profiler.hh>
#include <gz/common/VideoEncoder.hh>
#include <gz/gui/Application.hh>
#include <gz/gui/GuiEvents.hh>
#include <gz/gui/MainWindow.hh>
#include <gz/plugin/Register.hh>
#include <gz/rendering/Camera.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/Scene.hh>
#include <gz/transport/Node.hh>
#include <gz/transport/Publisher.hh>

/// \brief condition variable for lockstepping video recording
/// todo(anyone) avoid using a global condition variable when we support
/// multiple viewports in the future.
std::condition_variable g_renderCv;

namespace gz::sim
{
  class VideoRecorderPrivate
  {
    /// \brief Capture a video frame in the render thread.
    public: void OnRender();

    /// \brief Initialize rendering and transport.
    public: void Initialize();

    /// \brief Callback for the /gui/record_video service.
    public: bool OnRecordService(const msgs::VideoRecord &_msg,
                                 msgs::Boolean &_res);

    /// \brief Gazebo communication node.
    public: transport::Node node;

    /// \brief Pointer to the camera being recorded
    public: rendering::CameraPtr camera{nullptr};

    /// \brief Pointer to the 3D scene
    public: rendering::ScenePtr scene{nullptr};

    /// \brief Video encoder
    public: common::VideoEncoder videoEncoder;

    /// \brief Image from user camera
    public: rendering::Image cameraImage;

    /// \brief True to record a video from the user camera
    public: bool recordVideo = false;

    /// \brief Video encoding format
    public: std::string format = "mp4";

    /// \brief True if a target filename was explicitly configured
    public: bool hasSaveFilename = false;

    /// \brief Use sim time as timestamp during video recording
    /// By default (false), video encoding is done using real time.
    public: bool useSimTime = false;

    /// \brief Lockstep gui with ECM when recording
    public: bool lockstep = false;

    /// \brief Video recorder bitrate (bps)
    public: unsigned int bitrate = 2070000;

    /// \brief Start time of video recording
    public: std::chrono::steady_clock::time_point startTime;

    /// \brief Camera pose publisher
    public: transport::Node::Publisher recorderStatsPub;

    /// \brief Record stats topic name
    public: std::string recorderStatsTopic = "/gui/record_video/stats";

    /// \brief True to indicate video recording in progress
    public: bool recording = false;

    /// \brief mutex to protect the recording variable
    public: std::mutex recordMutex;

    /// \brief mutex to protect the render condition variable
    /// Used when recording in lockstep mode.
    public: std::mutex renderMutex;

    /// \brief Total time elapsed in simulation. This will not increase while
    /// paused.
    public: std::chrono::steady_clock::duration simTime{0};

    /// \brief Filename of the recorded video
    public: std::string filename;
  };
}

using namespace gz;
using namespace sim;

/////////////////////////////////////////////////
void VideoRecorderPrivate::Initialize()
{
  // Already initialized
  if (this->scene && this->camera)
    return;

  if (!this->scene)
    this->scene = rendering::sceneFromFirstRenderEngine();
  if (!this->scene)
    return;

  for (unsigned int i = 0; i < this->scene->NodeCount(); ++i)
  {
    auto cam = std::dynamic_pointer_cast<rendering::Camera>(
      this->scene->NodeByIndex(i));
    if (cam && cam->HasUserData("user-camera") &&
        std::get<bool>(cam->UserData("user-camera")))
    {
      this->camera = cam;
      gzdbg << "Video Recorder plugin is recording camera ["
             << this->camera->Name() << "]" << std::endl;
      break;
    }
  }

  if (!this->camera)
  {
    return;
  }

  // recorder stats topic
  if (!this->recorderStatsPub)
  {
    this->recorderStatsPub =
      this->node.Advertise<msgs::Time>(this->recorderStatsTopic);
    gzmsg << "Video recorder stats topic advertised on ["
           << this->recorderStatsTopic << "]" << std::endl;
  }
}

/////////////////////////////////////////////////
void VideoRecorderPrivate::OnRender()
{
  this->Initialize();
  if (!this->camera)
    return;

  // record video is requested
  {
    GZ_PROFILE("VideoRecorder Record Video");
    std::unique_lock<std::mutex> lock(this->recordMutex);
    if (this->recordVideo)
    {
      if (this->useSimTime && this->simTime.count() == 0)
        return;

      unsigned int width = this->camera->ImageWidth();
      unsigned int height = this->camera->ImageHeight();
      if (width == 0 || height == 0)
        return;

      if (this->cameraImage.Width() != width ||
          this->cameraImage.Height() != height)
      {
        this->cameraImage = this->camera->CreateImage();
      }

      // Video recorder is on. Add more frames to it
      if (this->videoEncoder.IsEncoding())
      {
        this->camera->Copy(this->cameraImage);

        std::chrono::steady_clock::time_point t =
            std::chrono::steady_clock::now();
        if (this->useSimTime)
        {
          t = std::chrono::steady_clock::time_point(
              this->simTime);
        }
        bool frameAdded = this->videoEncoder.AddFrame(
            this->cameraImage.Data<unsigned char>(), width, height, t);

        if (frameAdded)
        {
          // publish recorder stats
          if (this->startTime ==
              std::chrono::steady_clock::time_point(
              std::chrono::duration(std::chrono::seconds(0))))
          {
            // start time, i.e. time when first frame is added
            this->startTime = t;
          }

          std::chrono::steady_clock::duration dt;
          dt = t - this->startTime;
          int64_t sec, nsec;
          std::tie(sec, nsec) = gz::math::durationToSecNsec(dt);
          msgs::Time msg;
          msg.set_sec(sec);
          msg.set_nsec(nsec);
          this->recorderStatsPub.Publish(msg);
        }
      }
      // Video recorder is idle. Start recording.
      else
      {
        if (this->useSimTime)
          gzmsg << "Recording video using sim time." << std::endl;
        if (this->lockstep)
        {
          gzmsg << "Recording video in lockstep mode" << std::endl;
          if (!this->useSimTime)
          {
            gzwarn << "It is recommended to set <use_sim_time> to true "
                    << "when recording video in lockstep mode." << std::endl;
          }
        }
        gzmsg << "Recording video using bitrate: "
               << this->bitrate <<  std::endl;
        this->videoEncoder.Start(this->format,
            this->filename, width, height, 25,
            this->bitrate);
        this->startTime = std::chrono::steady_clock::time_point(
            std::chrono::duration(std::chrono::seconds(0)));
      }
    }
    else if (this->videoEncoder.IsEncoding())
    {
      if (this->hasSaveFilename)
        this->videoEncoder.SaveToFile(this->filename);
      else
        this->videoEncoder.Stop();
    }
  }
  // only has an effect in video recording lockstep mode
  // this notifies ECM to continue updating the scene
  g_renderCv.notify_one();
}

/////////////////////////////////////////////////
bool VideoRecorderPrivate::OnRecordService(const msgs::VideoRecord &_msg,
                                           msgs::Boolean &_res)
{
  std::unique_lock<std::mutex> lock(this->recordMutex);
  if (_msg.start())
  {
    if (!_msg.format().empty())
      this->format = _msg.format();
    else if (this->format.empty())
      this->format = "mp4";

    if (!_msg.save_filename().empty())
    {
      this->filename = _msg.save_filename();
      this->hasSaveFilename = true;
    }
    else if (this->filename.empty())
    {
      this->filename = "gz_recording." + this->format;
    }
    this->recordVideo = true;
    this->recording = true;
    gzmsg << "Starting GUI video recording to [" << this->filename << "]"
          << std::endl;
    _res.set_data(true);
    return true;
  }
  else if (_msg.stop())
  {
    this->recordVideo = false;
    this->recording = false;
    if (this->videoEncoder.IsEncoding())
    {
      this->videoEncoder.SaveToFile(this->filename);
      gzmsg << "Stopped GUI video recording. Saved to [" << this->filename
            << "]" << std::endl;
    }
    lock.unlock();
    g_renderCv.notify_all();
    _res.set_data(true);
    return true;
  }
  _res.set_data(false);
  return false;
}

/////////////////////////////////////////////////
VideoRecorder::VideoRecorder()
  : GuiSystem(), dataPtr(std::make_unique<VideoRecorderPrivate>())
{
}

/////////////////////////////////////////////////
VideoRecorder::~VideoRecorder()
{
  this->StopRecording();
}

//////////////////////////////////////////////////
void VideoRecorder::Update(const UpdateInfo &_info,
    EntityComponentManager & /*_ecm*/)
{
  bool waitLockstep = false;
  {
    std::unique_lock<std::mutex> lock(this->dataPtr->recordMutex);
    this->dataPtr->simTime = _info.simTime;
    waitLockstep = this->dataPtr->recording && this->dataPtr->lockstep;
  }

  // check if video recording is enabled and if we need to lock step
  // ECM updates with GUI rendering during video recording
  if (waitLockstep)
  {
    std::unique_lock<std::mutex> lock2(this->dataPtr->renderMutex);
    g_renderCv.wait(lock2);
  }
}

/////////////////////////////////////////////////
void VideoRecorder::LoadConfig(const tinyxml2::XMLElement * _pluginElem)
{
  if (this->title.empty())
    this->title = "Video recorder";

  // Custom parameters
  if (_pluginElem)
  {
    if (auto elem = _pluginElem->FirstChildElement("record_video"))
    {
      if (auto useSimTimeElem = elem->FirstChildElement("use_sim_time"))
      {
        bool useSimTime = false;
        if (useSimTimeElem->QueryBoolText(&useSimTime) != tinyxml2::XML_SUCCESS)
        {
          gzerr << "Failed to parse <use_sim_time> value: "
                 << useSimTimeElem->GetText() << std::endl;
        }
        else
        {
          this->dataPtr->useSimTime = useSimTime;
        }
      }
      if (auto lockstepElem = elem->FirstChildElement("lockstep"))
      {
        bool lockstep = false;
        if (lockstepElem->QueryBoolText(&lockstep) != tinyxml2::XML_SUCCESS)
        {
          gzerr << "Failed to parse <lockstep> value: "
                 << lockstepElem->GetText() << std::endl;
        }
        else
        {
          this->dataPtr->lockstep = lockstep;
        }
      }
      if (auto bitrateElem = elem->FirstChildElement("bitrate"))
      {
        unsigned int bitrate = 0u;
        std::stringstream bitrateStr;
        bitrateStr << std::string(bitrateElem->GetText());
        bitrateStr >> bitrate;
        if (bitrate > 0u)
        {
          this->dataPtr->bitrate = bitrate;
        }
        else
        {
          gzerr << "Video recorder bitrate must be larger than 0"
                 << std::endl;
        }
      }
      if (auto formatElem = elem->FirstChildElement("format"))
      {
        if (formatElem->GetText())
          this->dataPtr->format = formatElem->GetText();
      }
      if (this->dataPtr->format.empty())
        this->dataPtr->format = "mp4";

      auto filenameElem = elem->FirstChildElement("save_filename");
      if (!filenameElem)
        filenameElem = elem->FirstChildElement("filename");
      if (filenameElem && filenameElem->GetText())
      {
        this->dataPtr->filename = filenameElem->GetText();
        this->dataPtr->hasSaveFilename = true;
      }
      else if (this->dataPtr->filename.empty())
      {
        this->dataPtr->filename = "gz_recording." + this->dataPtr->format;
      }

      auto startElem = elem->FirstChildElement("start_recording");
      if (!startElem)
        startElem = elem->FirstChildElement("start");
      if (!startElem)
        startElem = elem->FirstChildElement("auto_start");
      if (startElem)
      {
        bool startRecording = false;
        if (startElem->QueryBoolText(&startRecording) == tinyxml2::XML_SUCCESS &&
            startRecording)
        {
          this->dataPtr->recordVideo = true;
          this->dataPtr->recording = true;
          gzmsg << "Video recorder auto-start enabled. Output file: ["
                << this->dataPtr->filename << "]" << std::endl;
        }
      }
    }
  }

  std::string service = "/gui/record_video";
  this->dataPtr->node.Advertise(service,
      &VideoRecorderPrivate::OnRecordService, this->dataPtr.get());
  gzmsg << "Video recorder service advertised on [" << service << "]"
        << std::endl;

  connect(qApp, &QCoreApplication::aboutToQuit, this, [this]() {
    this->StopRecording();
  });

  gz::gui::App()->findChild<
      gz::gui::MainWindow *>()->installEventFilter(this);
}

/////////////////////////////////////////////////
bool VideoRecorder::eventFilter(QObject *_obj, QEvent *_event)
{
  if (_event->type() == gui::events::Render::kType)
  {
    this->dataPtr->OnRender();
  }
  // Standard event processing
  return QObject::eventFilter(_obj, _event);
}

/////////////////////////////////////////////////
void VideoRecorder::StopRecording()
{
  std::unique_lock<std::mutex> lock(this->dataPtr->recordMutex);
  this->dataPtr->recordVideo = false;
  this->dataPtr->recording = false;
  if (this->dataPtr->videoEncoder.IsEncoding())
  {
    this->dataPtr->videoEncoder.SaveToFile(this->dataPtr->filename);
    gzmsg << "Video recording stopped and saved to: "
          << this->dataPtr->filename << std::endl;
  }
  lock.unlock();
  g_renderCv.notify_all();
  emit this->RecordingChanged();
}

/////////////////////////////////////////////////
bool VideoRecorder::Recording() const
{
  return this->dataPtr->recording;
}

/////////////////////////////////////////////////
bool VideoRecorder::HasSaveFilename() const
{
  return this->dataPtr->hasSaveFilename;
}

/////////////////////////////////////////////////
void VideoRecorder::OnStart(const QString &_format)
{
  std::unique_lock<std::mutex> lock(this->dataPtr->recordMutex);
  this->dataPtr->format = _format.toStdString();
  if (!this->dataPtr->hasSaveFilename)
    this->dataPtr->filename = "gz_recording." + this->dataPtr->format;
  this->dataPtr->recordVideo = true;
  this->dataPtr->recording = true;
  emit this->RecordingChanged();
}

/////////////////////////////////////////////////
void VideoRecorder::OnStop()
{
  this->StopRecording();
}

/////////////////////////////////////////////////
void VideoRecorder::OnSave(const QString &_url)
{
  std::string path = QUrl(_url).toLocalFile().toStdString();

  // If we cannot find an extension in the user entered file name,
  // append the format of the selected codec
  if (common::basename(path).find(".") == std::string::npos)
  {
    // Get the user selected file extension
    std::string filenameBaseName = common::basename(this->dataPtr->filename);
    std::string::size_type filenameExtensionIndex =
      filenameBaseName.rfind(".");
    std::string fileExtension =
      filenameBaseName.substr(filenameExtensionIndex + 1);

    // Append file extension to the user entered path
    path += "." + fileExtension;
  }

  bool result = common::moveFile(this->dataPtr->filename, path);

  if (!result)
  {
    gzerr  << "Unable to rename file from[" << this->dataPtr->filename
      << "] to [" << path << "]" << std::endl;
  }
  else
  {
    gzmsg << "Video saved to: " << path << std::endl;
  }
}

/////////////////////////////////////////////////
void VideoRecorder::OnCancel()
{
  if (common::exists(this->dataPtr->filename))
    std::remove(this->dataPtr->filename.c_str());
}

// Register this plugin
GZ_ADD_PLUGIN(VideoRecorder,
              gz::gui::Plugin)
