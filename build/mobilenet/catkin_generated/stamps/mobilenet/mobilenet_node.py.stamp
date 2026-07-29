#!/usr/bin/env python3
import os

import rospy
import torch
import torch.nn as nn
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import Image
from std_msgs.msg import Int32, Float32
from torchvision import models, transforms


class MobileNetV3RosClassifier:
    def __init__(self):
        self.image_topic = rospy.get_param('~image_topic', '/tracking_roi_image')
        self.result_topic = rospy.get_param('~result_topic', '/drone_classifier/result')
        self.conf_topic = rospy.get_param('~confidence_topic', '/drone_classifier/confidence')
        self.model_path = rospy.get_param(
            '~model_path',
            'best_mobilenetv3_small_64x64.pt',
        )
        self.input_size = int(rospy.get_param('~input_size', 64))
        self.device_name = rospy.get_param('~device', 'cuda' if torch.cuda.is_available() else 'cpu')

        self.device = torch.device(self.device_name)
        self.bridge = CvBridge()

        self.model, self.idx_to_class = self._load_model(self.model_path)
        self.model.eval()

        self.tf = transforms.Compose([
            transforms.ToPILImage(),
            transforms.Resize((self.input_size, self.input_size)),
            transforms.ToTensor(),
            transforms.Normalize([0.485, 0.456, 0.406], [0.229, 0.224, 0.225]),
        ])

        self.pub_result = rospy.Publisher(self.result_topic, Int32, queue_size=10)
        self.pub_conf = rospy.Publisher(self.conf_topic, Float32, queue_size=10)

        self.sub = rospy.Subscriber(self.image_topic, Image, self.image_callback, queue_size=1, buff_size=2**24)

        rospy.loginfo('MobileNetV3 ROS classifier started')
        rospy.loginfo('image_topic: %s', self.image_topic)
        rospy.loginfo('result_topic: %s (1=drone, 0=non_drone)', self.result_topic)
        rospy.loginfo('model_path: %s', self.model_path)
        rospy.loginfo('device: %s', str(self.device))

    def _load_model(self, ckpt_path):
        if not os.path.exists(ckpt_path):
            raise FileNotFoundError('Checkpoint not found: {}'.format(ckpt_path))

        ckpt = torch.load(ckpt_path, map_location=self.device)

        if isinstance(ckpt, dict) and 'model_state_dict' in ckpt:
            state_dict = ckpt['model_state_dict']
            class_to_idx = ckpt.get('class_to_idx', None)
        elif isinstance(ckpt, dict):
            state_dict = ckpt
            class_to_idx = None
        else:
            raise ValueError('Unsupported checkpoint format')

        if not class_to_idx:
            class_to_idx = {'drone': 0, 'non_drone': 1}

        idx_to_class = {idx: cls for cls, idx in class_to_idx.items()}

        model = models.mobilenet_v3_small(weights=None)
        in_features = model.classifier[-1].in_features
        model.classifier[-1] = nn.Linear(in_features, 2)
        model.load_state_dict(state_dict, strict=True)
        model.to(self.device)

        return model, idx_to_class

    @torch.no_grad()
    def image_callback(self, msg):
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except CvBridgeError as e:
            rospy.logwarn('cv_bridge conversion failed: %s', str(e))
            return

        rgb = bgr[:, :, ::-1]
        x = self.tf(rgb).unsqueeze(0).to(self.device)

        logits = self.model(x)
        probs = torch.softmax(logits, dim=1)[0]
        pred_idx = int(torch.argmax(probs).item())
        pred_label = self.idx_to_class.get(pred_idx, 'non_drone')
        pred_conf = float(probs[pred_idx].item())

        # Required mapping: 1=drone, 0=non_drone
        result = 1 if pred_label == 'drone' else 0

        self.pub_result.publish(Int32(data=result))
        self.pub_conf.publish(Float32(data=pred_conf))


def main():
    rospy.init_node('mobilenetv3_drone_classifier', anonymous=False)
    try:
        MobileNetV3RosClassifier()
        rospy.spin()
    except Exception as e:
        rospy.logerr('Classifier node init failed: %s', str(e))


if __name__ == '__main__':
    main()
