using System;
using System.IO;
using OnlyKinect;

class Quickstart {
    private static void Main() {
        OnlyKinectLibrary.SetLogHandler((level, message) => Console.WriteLine("[" + level + "] " + message));
        Console.WriteLine("OnlyKinect " + OnlyKinectLibrary.Version + ", V1: " + OnlyKinectLibrary.HasKinectV1 + ", V2: " + OnlyKinectLibrary.HasKinectV2);
        foreach (DepthPipeline pipeline in OnlyKinectLibrary.AvailablePipelines) Console.WriteLine("  Kinect V2 depth pipeline in this build: " + pipeline);

        using (var devices = new KinectDeviceList()) {
            if (devices.Detect() == 0) {
                Console.WriteLine("No Kinect found.");
                return;
            }

            KinectDevice device = devices[0];
            Console.WriteLine("Using " + device.Sensor + " " + device.Serial);

            if (device.Sensor == OkSensor.KinectV1) device.TrySetNearMode(false);
            if (device.Sensor == OkSensor.KinectV2) device.DepthPipeline = DepthPipeline.Auto;

            using (KinectStream stream = device.CreateStream())
            using (var tracker = new HumanoidTracker(stream))
            using (var filter = new SkeletonFilter()) {
                tracker.FrameRate = 30;
                tracker.FollowMotion = FollowMotion.FloorFirst;
                tracker.SkeletonFilter = filter;
                tracker.PersonChanged += (id, found) => Console.WriteLine("person " + id + (found ? " found" : " lost"));

                tracker.Start();

                bool photoTaken = false;
                ulong last = 0;
                DateTime end = DateTime.Now.AddSeconds(30);
                while (DateTime.Now < end) {
                    if (!tracker.WaitForFrame(last, 200)) continue;

                    using (TrackerFrame frame = tracker.AcquireFrame()) {
                        last = frame.Number;
                        foreach (OkSkeleton skeleton in frame.GetSkeletons()) {
                            OkJoint head = skeleton.GetJoint(OkJointType.Head);
                            OkJoint hand = skeleton.GetJoint(OkJointType.HandRight);
                            float elbow = OnlyKinectLibrary.GetAngle(skeleton.GetJoint(OkJointType.ShoulderRight), skeleton.GetJoint(OkJointType.ElbowRight), hand);
                            Console.WriteLine(string.Format("person {0}: head {1:F2} {2:F2} {3:F2} m, right elbow {4:F0} deg, right hand {5} {6:P0}, right hand speed {7:F2} m/s",
                                skeleton.personId, head.x, head.y, head.z, elbow, skeleton.rightHand.State, skeleton.rightHand.confidence, hand.Speed));
                        }

                        if (!photoTaken && frame.ClosestPersonId >= 0) {
                            photoTaken = true;
                            frame.Segmentation.SavePhoto("person.png", PersonSelection.Of(frame.ClosestPersonId), crop: true);
                            stream.SavePhoto("whole.png");

                            OkFrameInfo info;
                            ushort[] depth = frame.Segmentation.GetDepth(PersonSelection.Everybody, false, out info);
                            int pixels = 0;
                            foreach (ushort millimeters in depth) if (millimeters != 0) pixels++;
                            Console.WriteLine("saved person.png and whole.png; depth cutout is " + info.width + "x" + info.height + " with " + pixels + " pixels of people");

                            filter.SetAnchor(-1, OkAnchor.Horizontal);
                            filter.Freeze(-1, OkPart.Legs);
                        }
                    }
                }

                tracker.Stop();
            }
        }
    }
}
