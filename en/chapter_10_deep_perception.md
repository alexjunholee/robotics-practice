# Ch.10 — Deep Learning for Perception

While geometric computer vision (Ch.9) pinpoints image edges and the coordinates of 3D points, deep-learning-based perception reads what those points represent. Trained to learn visual representations directly from data, neural networks identify an object's category (classification), locate it with a bounding box (object detection), and separate boundaries down to individual pixels (segmentation). For a robot to pick a target part from a cluttered workbench or steer around pedestrians, this semantic understanding must work together with geometric measurements.

---

## 10.1 Choosing a Framework

To run and tune perception models directly, you first need to get comfortable with one deep-learning framework. Your primary framework determines how easily you can pull in public research code and pretrained models from papers. Once you work through the full cycle of model definition, training, inference, and debugging in one framework, you can quickly read and follow codebases written in others.

### 10.1.1 PyTorch (Recommended)

**PyTorch** is the recommended starting point for robotics and computer vision research. Because it follows a dynamic computation graph (eager execution) that runs line by line in code order, intermediate tensor shapes and values are easy to inspect directly with a standard Python debugger. Ecosystems such as `torchvision` and `timm` let you load vetted pretrained models in a few lines. Most recent papers also release their public implementations in PyTorch, making it straightforward to adapt and modify research code for experiments.

For a CUDA 12.1 environment, the installation command is:

```bash
# CUDA 12.1 build
pip install torch torchvision torchaudio --index-url https://download.pytorch.org/whl/cu121
```

The basic pattern for creating a tensor, checking for GPU availability, and moving it to the device is as follows:

```python
import torch
import torch.nn as nn

# Create a tensor
x = torch.randn(32, 3, 224, 224)  # (batch, channel, height, width)

# Use GPU
device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
x = x.to(device)
```

> **Further reading**
> - [PyTorch Official Tutorials](https://docs.pytorch.org/tutorials/) — Covers topics from the basics to advanced workflows.
> - [d2l.ai (Dive into Deep Learning)](https://d2l.ai/) — Interactive textbook pairing mathematical derivations with runnable PyTorch code.
> - [Andrej Karpathy — Neural Networks: Zero to Hero](https://www.youtube.com/playlist?list=PLAqhIrjkxbuWI23v9cThsA9GvCAUhRvKZ) — Former Tesla AI Director explains neural networks from scratch.
> - [Jaejun Yoo's Playground](https://jaejunyoo.blogspot.com/search/label/kr) — Korean-language blog explaining generative models such as GANs and VAEs.

### 10.1.2 TensorFlow / JAX

In both industry and research, you will also encounter **TensorFlow** and **JAX** alongside PyTorch. TensorFlow provides mature production-server deployment tooling and excels at running lightweight models on mobile devices and small edge boards such as a Raspberry Pi. Its edge runtime is TF Lite, renamed **LiteRT** in September 2024. By contrast, JAX is a high-performance numerical computing library built around functional programming that combines automatic differentiation with XLA compilation. It is used mainly for research and appears widely in public Google DeepMind codebases. You do not need to master all three from the start. Use PyTorch as your primary tool, and learn enough to recognize each framework's role when it shows up in a project or paper.

> **Further reading**
> - [TensorFlow Official Guide](https://www.tensorflow.org/guide) — Covers workflows through TFLite conversion.
> - [JAX Official Docs](https://docs.jax.dev/en/latest/) — Functional deep-learning framework.

---

## 10.2 Deep Learning Fundamentals

Complex detection and segmentation models ultimately rely on two core architectural blocks. One is the **convolution** structure of **Convolutional Neural Networks (CNNs)**, used in models like ResNet to extract local patterns hierarchically. The other is the **attention** structure of **Transformers**, used in ViT and DETR to connect context across the entire image at once.

### 10.2.1 Convolutional Neural Network (CNN)

Hand-crafted methods such as SIFT or ORB in Ch.9 locate corners and edges using fixed filters designed from mathematical intuition. By contrast, a **CNN** slides small filters (kernels) across the image grid to extract spatial features. Instead of being set manually, the filter weights are learned from data as the network optimizes its training objective. As a result, shallow layers capture simple edges and color contrasts, while deeper layers combine them into higher-level parts such as wheels or handles, forming a hierarchical representation.

In a typical CNN, four components work together in a block:

- **Convolution layer**: extracts spatial features from local regions using learnable filters.
- **Batch normalization**: normalizes each layer's output distribution, reducing exploding or vanishing gradients during training and stabilizing convergence.
- **Activation**: applies a nonlinear function such as ReLU or GELU so that stacked layers do not collapse into a simple linear transformation.
- **Pooling layer**: reduces the spatial resolution of feature maps via Max or Average operations, lowering computation and providing tolerance to small spatial shifts.

In PyTorch, a basic convolution block typically consists of three operations: `Conv2d → BatchNorm2d → ReLU`.

```python
# Simple CNN block
class ConvBlock(nn.Module):
    def __init__(self, in_ch, out_ch):
        super().__init__()
        self.conv = nn.Conv2d(in_ch, out_ch, kernel_size=3, padding=1)
        self.bn = nn.BatchNorm2d(out_ch)
        self.relu = nn.ReLU(inplace=True)

    def forward(self, x):
        return self.relu(self.bn(self.conv(x)))
```

From a linear-algebra perspective, convolution repeatedly computes the inner product between filter weights and an image patch at each spatial location. With `stride=1`, setting `kernel_size=3` and `padding=1` adds a one-pixel border of zero padding around the edges so the output feature map keeps the same height and width as the input. This combination appears routinely in CNN code whenever you want to increase channel depth while preserving spatial resolution.

> **Further reading**
> - [Stanford CS231n — Convolutional Neural Networks for Visual Recognition](https://www.youtube.com/playlist?list=PLoROMvodv4rMFqRtEuo6SGjY4XbRIVRd4) — Classic lecture series covering CNN foundations and visual recognition.
> - [d2l.ai — CNN chapter](https://d2l.ai/chapter_convolutional-neural-networks/index.html) — Code and math side by side.
> - [3Blue1Brown — But what is a Neural Network?](https://www.youtube.com/watch?v=aircAruvnKk) — Visual intuition for layered neural representations.

### 10.2.2 Attention & Transformer

A single convolutional layer inspects only a narrow local neighborhood, such as a 3×3 patch. Connecting distant regions like the left and right edges of an image therefore requires stacking many layers to widen the **receptive field**. The receptive field is the input region that influences a single output pixel. By contrast, a Transformer's **self-attention** compares every pair of positions in the input sequence directly within a single layer, capturing long-range context at once.

```
Attention(Q, K, V) = softmax(QK^T / √d_k) V
```

In this equation, the dot product of Query (`Q`) and Key (`K`) computes relevance scores for every pair of positions, scaling by `√d_k` stabilizes magnitudes, and `softmax` normalizes the weights before taking a weighted sum of Value (`V`). To apply this mechanism directly to images, the **Vision Transformer (ViT)** splits an image into fixed-size square patches such as 16×16. It then flattens each patch into a token analogous to a word in NLP and feeds the sequence into a Transformer encoder. The original ViT paper showed that with large-scale pretraining, a pure Transformer can match or surpass CNNs in classification accuracy. Since 2020, both pure Transformers and CNN–Transformer hybrids have become standard across classification, detection, and segmentation.

> **Further reading**
> - [Vaswani et al., "Attention Is All You Need" (2017)](https://arxiv.org/abs/1706.03762) — The original Transformer paper.
> - [Dosovitskiy et al., "An Image is Worth 16x16 Words" (2020)](https://arxiv.org/abs/2010.11929) — The original ViT paper.
> - [Yannic Kilcher — Vision Transformer explanation](https://www.youtube.com/watch?v=TrdevFK_am4) — Accessible walk-through of the ViT architecture.
> - [Andrej Karpathy — Let's build GPT from scratch](https://www.youtube.com/watch?v=kCc8FmEb1nY) — Builds a Transformer from the ground up; NLP-focused, yet directly clarifies ViT's attention mechanics.

---

## 10.3 Image Classification

In practice, a robot rarely stops at a single image-level label such as "this image shows a mug." Even so, **image classification** serves as the starting point for downstream vision tasks. Object detectors and pixel segmentation networks embed classifiers inside their prediction heads. More importantly, a **backbone** (feature extractor) pretrained on a large-scale classification dataset such as ImageNet forms the structural base for most vision models.

Four model families capture the main architectural trade-offs in classification backbones:

| Model | Characteristics | Use |
| --- | --- | --- |
| ResNet | Stable training even in deep networks via residual connections | Backbone network |
| EfficientNet | Compound scaling of depth, width, and resolution together | Mobile and compute-constrained environments |
| ViT | Transformer-based | When pretraining on large-scale data |
| ConvNeXt | Incorporates ViT design choices into a CNN | CNN backbone alternative to ViT |

Among these, the **residual connection** introduced by **ResNet** in 2015 became a standard building block of deep neural network design. By adding a block's input `x` directly to its output `F(x)` to produce `F(x) + x`, this shortcut keeps backpropagated gradients from vanishing and enables stable training across dozens or over a hundred layers. Most subsequent architectures, including Transformers, have adopted residual connections in their core blocks.

In practice, rather than training a perception model from random weights for a new robot task, teams rely on **transfer learning**. A model that has already learned visual patterns on a dataset such as ImageNet has its final classification layer removed so the preceding feature representation can be reused. Even when a new domain has only a few hundred to a few thousand labeled images, this provides a solid visual representation from the start.

```python
import torchvision.models as models

# Pretrained ResNet50
model = models.resnet50(weights='IMAGENET1K_V2')

# Use as a feature extractor
model.fc = nn.Identity()  # remove the last FC
features = model(x)  # (batch, 2048)
```

> **Further reading**
> - [He et al., "Deep Residual Learning for Image Recognition" (2015)](https://arxiv.org/abs/1512.03385) — The original ResNet paper.
> - [Papers With Code — Image Classification (Internet Archive snapshot prior to 2025 shutdown)](https://web.archive.org/web/20241228230436/https://paperswithcode.com/task/image-classification) — Starting point for public implementations and historical leaderboards; verify current numbers and protocols on each benchmark's official page and source paper.
> - [timm (PyTorch Image Models) library](https://github.com/huggingface/pytorch-image-models) — Unified interface for hundreds of pretrained vision backbones.
> - [Stanford CS231n — Training Neural Networks](https://www.youtube.com/playlist?list=PLoROMvodv4rMFqRtEuo6SGjY4XbRIVRd4) — Practical guidance on optimization, normalization, and regularization.

---

## 10.4 Object Detection

Knowing that a cup appears somewhere in an image is not enough for a robot arm to grasp it; manipulation and autonomous driving require knowing both *what* each object is and *where* it sits. **Object detection** solves both simultaneously by predicting a class label and a 2D bounding box for every detected instance.

### 10.4.1 Two-Stage Detectors

Two-stage detectors split localization and recognition into a coarse proposal step followed by fine region refinement. **Faster R-CNN** exemplifies this paradigm:

1. A **Region Proposal Network (RPN)** scans feature maps to propose candidate object regions.
2. **RoI Pooling** extracts fixed-size feature crops for each candidate box.
3. Separate heads classify each region and refine its bounding-box coordinates.

Although this two-stage verification yields high detection accuracy, repeating classification and regression on every proposal makes inference slower than in single-stage methods. Even so, this "propose first, refine second" design became the foundation for Mask R-CNN, which extends detection to pixel-level masks.

### 10.4.2 One-Stage Detectors

When a moving robot must avoid obstacles in real time or pick objects from a conveyor belt, cutting inference latency outweighs marginal gains in accuracy. **You Only Look Once (YOLO)** broke this bottleneck with a one-stage architecture that divides the image into a grid and predicts bounding boxes and class probabilities for every cell in a single forward pass. The original paper achieved 45 frames per second (45 FPS), demonstrating real-time object detection, and the family has continued to evolve through YOLOv5, YOLOv8, and YOLO11 (Ultralytics). In particular, Ultralytics' YOLOv8 and YOLO11 streamline installation, custom dataset training, and inference, making them common first choices for robotics prototyping.

```python
from ultralytics import YOLO

# Load the model and run inference
model = YOLO('yolov8n.pt')  # nano model
results = model('image.jpg')

# Visualize the results
results[0].show()
```

Another representative one-stage model, **Single Shot Detector (SSD)**, predicts bounding boxes across feature maps at multiple resolutions to handle objects of varying sizes. However, weak feature fusion between shallow and deep layers made early SSD struggle with small objects. YOLOv3 and later models substantially improved small-object detection by adopting multi-scale prediction structures similar to Feature Pyramid Networks (FPN).

> **Further reading**
> - [Redmon et al., "You Only Look Once: Unified, Real-Time Object Detection" (2016)](https://arxiv.org/abs/1506.02640) — The original YOLO paper.
> - [Ultralytics YOLOv8 docs](https://docs.ultralytics.com/) — End-to-end documentation from installation to custom dataset training.
> - [Papers With Code — Object Detection (Internet Archive snapshot prior to 2025 shutdown)](https://web.archive.org/web/20250115141015/https://paperswithcode.com/task/object-detection) — Starting point for public code and historical leaderboards; verify current metrics and protocols in the official benchmarks and papers.
> - [Dark Programmer — Understanding precision and recall](https://darkpgmr.tistory.com/162) — Explains detection evaluation metrics in Korean.

### 10.4.3 Transformer-based

Conventional one-stage and two-stage detectors relied heavily on hand-designed heuristics, tiling thousands of anchor boxes across the image and pruning overlapping predictions with non-maximum suppression (NMS). **Detection Transformer (DETR)** removes those heuristics by reframing object detection as predicting a fixed-size set of objects. A fixed number of learnable `object query` vectors attend to image features via cross-attention, outputting final boxes and classes directly and enabling end-to-end training without anchors or NMS.

Early DETR models required many training epochs for attention weights to converge. Follow-up work later extended Transformer detectors into real-time detection. Examples include Deformable DETR, which focuses attention locally around reference points, as well as DINO, which raises detection accuracy and convergence speed, and Co-DETR. Here, DINO refers to the DETR-based detector, which is distinct from the self-supervised DINOv2 backbone covered in §10.9.

> **Further reading**
> - [Carion et al., "End-to-End Object Detection with Transformers" (2020)](https://arxiv.org/abs/2005.12872) — The original DETR paper.
> - [Yannic Kilcher — DETR explanation](https://www.youtube.com/watch?v=T35ba_VXkMY) — Visual walkthrough of bipartite matching and object queries.
> - [HuggingFace — Object Detection guide](https://huggingface.co/docs/transformers/tasks/object_detection) — Running DETR models with the `transformers` library.
> - [Zhao et al., "DETRs Beat YOLOs on Real-time Object Detection" (RT-DETR, CVPR 2024, arXiv:2304.08069)](https://arxiv.org/abs/2304.08069) — Reports speed-accuracy gains for real-time DETR variants under the paper's benchmark protocol.
> - [Cheng et al., "YOLO-World: Real-Time Open-Vocabulary Object Detection" (CVPR 2024, arXiv:2401.17270)](https://arxiv.org/abs/2401.17270) — Extends YOLO with text-prompted open-vocabulary detection.

---

## 10.5 Semantic Segmentation

Bounding boxes enclose background pixels alongside the object. That makes them too coarse when a robot needs to grasp a slender tool handle or follow the edge between a road and a sidewalk. **Semantic segmentation** assigns a class label to every pixel in the image, tracing fine boundaries between objects and background. Separating drivable road, sidewalk, and lane markings in autonomous driving is a typical use case. Still, a predicted segmentation mask does not always align exactly with the true physical contour. Robotic grasping pipelines therefore pair it with depth measurements, instance separation, and prediction uncertainty to leave a safety margin.

Representative pixel-level segmentation architectures evolved around different strategies for restoring spatial resolution and widening context:

| Model | Characteristics |
| --- | --- |
| FCN | Early model performing end-to-end segmentation using convolutions alone without fully connected layers |
| U-Net | Encoder-decoder structure, proposed for medical image segmentation |
| DeepLab v3+ | Aggregates multi-scale context via atrous (dilated) convolutions |
| SegFormer | Transformer encoder with a lightweight MLP decoder |

Among these, **U-Net** established a template used well beyond segmentation. Its encoder downsamples spatial resolution to compress global context ("what is in the scene"), and its decoder upsamples back to the original pixel grid. To recover sharp boundary details easily lost during upsampling, a **skip connection** passes feature maps directly from the same-resolution encoder stage to the decoder. This encoder-decoder plus skip-connection pattern also serves as a core backbone in monocular depth estimation and image generation models.

Using the HuggingFace `transformers` library, you can load a lightweight Transformer segmentation model such as SegFormer directly for inference:

```python
# Using a segmentation model (transformers library)
from transformers import SegformerForSemanticSegmentation

model = SegformerForSemanticSegmentation.from_pretrained(
    "nvidia/segformer-b0-finetuned-ade-512-512"
)
```

> **Further reading**
> - [Papers With Code — Semantic Segmentation (Internet Archive snapshot prior to 2025 shutdown)](https://web.archive.org/web/20241226120222/https://paperswithcode.com/task/semantic-segmentation) — Starting point for public implementations and historical leaderboards.
> - [HuggingFace — Image Segmentation](https://huggingface.co/docs/transformers/tasks/semantic_segmentation) — Guide to using models such as SegFormer.
> - [Two Minute Papers — videos on semantic segmentation](https://www.youtube.com/@TwoMinutePapers) — Short video overviews of research results.

---

## 10.6 Instance & Panoptic Segmentation

Semantic segmentation assigns only a class label ("chair") to each pixel, merging three adjacent chairs into a single region of "chair pixels." Yet instructing a robot to "pick up the chair on the left" or "move the second box in front" requires separating individual instances within the same class.

- **Instance Segmentation**: distinguishes and predicts a separate mask for each individual object ("chair 1, 2, 3") even within the same class. **Mask R-CNN** extends Faster R-CNN's region-proposal pipeline with a small branch that predicts pixel masks, solving box detection and instance segmentation together.
- **Panoptic Segmentation**: unifies semantic and instance segmentation in a single output. It numbers countable **things** (such as chairs or cars) by instance while grouping uncountable **stuff** (such as sky or road) into class-level regions to account for every pixel in the scene.

> **Further reading**
> - [He et al., "Mask R-CNN" (2017)](https://arxiv.org/abs/1703.06870) — The original Mask R-CNN paper.
> - [Detectron2](https://github.com/facebookresearch/detectron2) — Meta's detection and segmentation framework containing models such as Mask R-CNN.

---

## 10.7 Depth Estimation

While detection and segmentation read 2D information ("what is at which pixel"), a robot reaching for an object or avoiding an obstacle needs 3D depth to know how far away it is. **Monocular depth estimation** predicts per-pixel depth from a single RGB image without stereo cameras or heavy LiDAR sensors. Saving sensor cost and weight makes it especially useful on payload-constrained drones and compact mobile robots. Models trained on large datasets such as Depth Anything (2024) also broaden practical use by predicting consistent depth across unseen indoor and outdoor scenes.

Representative monocular depth models differ in training data scale and output units:

- **MiDaS**: laid the groundwork for general-purpose monocular depth estimation by mixing multiple depth datasets with different characteristics.
- **Depth Anything**: applied large-scale pseudo-labeling across roughly 62 million unlabeled images, substantially improving generalization to unseen environments.
- **ZoeDepth**: estimates absolute depth in meters (metric depth) rather than stopping at relative ordering.

```python
# Using Depth Anything
from transformers import pipeline

pipe = pipeline("depth-estimation", model="LiheYoung/depth-anything-base-hf")
result = pipe("image.jpg")
depth = result['depth']
```

When connecting a monocular depth model to robot control, always verify the **scale** of its output. By default, MiDaS and Depth Anything output **relative depth** rather than absolute distance. They tell you that object A is closer than object B and capture relative proportions, yet using those numbers directly as metric distances can cause collisions due to scale error. When path planning or grasping requires distance in meters, use a metric model such as ZoeDepth or the metric variant of Depth Anything V2, or calibrate scale using a separate sensor or geometric cue.

> **Further reading**
> - [Yang et al., "Depth Anything: Unleashing the Power of Large-Scale Unlabeled Data" (2024)](https://arxiv.org/abs/2401.10891) — The original Depth Anything paper.
> - [Godard et al., "Digging Into Self-Supervised Monocular Depth Estimation" (Monodepth2, ICCV 2019, arXiv:1806.01260)](https://arxiv.org/abs/1806.01260) — Common baseline for self-supervised monocular depth estimation.
> - [HuggingFace — Monocular Depth Estimation](https://huggingface.co/docs/transformers/tasks/monocular_depth_estimation) — Ready-to-run code examples.
> - [Papers With Code — Monocular Depth Estimation (Internet Archive snapshot prior to 2025 shutdown)](https://web.archive.org/web/20241128105333/https://paperswithcode.com/task/monocular-depth-estimation) — Starting point for public implementations and historical leaderboards.

---

## 10.8 Advanced: Training Recipes

Sometimes an off-the-shelf pretrained model is not enough, and you must train or fine-tune on robot-specific data. Even with the exact same network architecture, the training configuration strongly determines whether training converges and what final accuracy it reaches. Reproducing paper results requires aligning the model structure together with the learning-rate schedule, data augmentation, and regularization as a complete recipe.

Early in training, weights are still unstable and large update steps can cause gradients to spike, whereas later in training they need to settle steadily near a minimum of the loss. A **learning-rate schedule** controls this progression:

- **Cosine Annealing with Warm-up**: ramps the learning rate linearly from zero to the target peak over the initial warm-up epochs to get past early instability. It then decays the rate smoothly along a cosine curve toward the minimum. After warm-up, the decay phase follows:

$$\eta_t = \eta_{min} + \frac{1}{2}(\eta_{max} - \eta_{min})\left(1 + \cos\left(\frac{t \cdot \pi}{T}\right)\right)$$

Here `η_t` is the learning rate at epoch `t`, `η_max` and `η_min` are the starting and minimum values, and `T` is the total number of epochs over which cosine decay runs (`T_max` in the code below).

- **OneCycleLR**: a single-cycle schedule that raises the learning rate once to its maximum and then decays it gradually over the training run. Smith termed the resulting convergence in far fewer epochs than usual super-convergence.

```python
import torch.optim as optim

# Cosine Annealing (no warm-up). If you need warm-up, add it like pct_start in OneCycleLR below
optimizer = optim.AdamW(model.parameters(), lr=1e-4, weight_decay=0.05)
scheduler = optim.lr_scheduler.CosineAnnealingLR(optimizer, T_max=100)

# OneCycleLR
scheduler = optim.lr_scheduler.OneCycleLR(
    optimizer, max_lr=1e-3, total_steps=len(dataloader) * num_epochs,
    pct_start=0.1  # use the first 10% for warm-up
)
```

In vision problems with limited data, **data augmentation** perturbs inputs so the model does not overfit to lighting, viewpoint, or background variations. Different tasks rely on different combinations:

| Technique | Description | Main use |
|------|------|---------|
| RandAugment | selects N transformations at magnitude M at random | general classification |
| CutMix | replaces an image region with another image and mixes labels proportionally by area | classification |
| MixUp | linearly interpolates two images and their labels | classification |
| Mosaic | stitches 4 images into one | detection (YOLO family) |

With the `torchvision.transforms.v2` API, you can compose RandAugment and normalization cleanly in a few lines:

```python
import torch
import torchvision.transforms.v2 as T

# RandAugment
transform = T.Compose([
    T.RandAugment(num_ops=2, magnitude=9),
    T.ToImage(),                           # v2 uses ToImage + ToDtype instead of ToTensor
    T.ToDtype(torch.float32, scale=True),
    T.Normalize(mean=[0.485, 0.456, 0.406], std=[0.229, 0.224, 0.225]),
])
```

**Regularization** techniques are added so the network does not memorize incidental patterns in the training data:

- **Label Smoothing**: replaces sharp hard labels (1 for the target class, 0 elsewhere) with soft labels by subtracting `ε` (such as `0.1`) from the target probability and distributing it uniformly across all classes. This curbs overconfident predictions and is applied directly in PyTorch with `nn.CrossEntropyLoss(label_smoothing=0.1)`.
- **Stochastic Depth**: randomly skips residual blocks during training, producing an ensemble-like effect that reduces overfitting in deep ResNet-family models.
- **Weight Decay**: adds `weight_decay=0.01–0.05` to the optimizer to keep weights from growing too large. In particular, `AdamW` applies decoupled weight decay separately from the adaptive gradient update.

When training deep architectures such as Transformers where attention scores can shift abruptly, use **gradient clipping**. Capping the norm of the gradient vector prevents weights from diverging during updates:

```python
torch.nn.utils.clip_grad_norm_(model.parameters(), max_norm=1.0)
```

When monitoring training logs, the shape of the loss curves quickly reveals both the cause of a problem and the adjustment to make:

| Pattern | Diagnosis | Response |
|------|------|------|
| train loss decreasing, val loss increasing | Overfitting | add augmentation, increase dropout/weight decay, get more data |
| train loss stuck at a high value | Underfitting | increase model size, adjust learning rate, reduce augmentation |
| train loss oscillates heavily | Learning rate too high | decrease learning rate |
| train loss becomes NaN | Gradient explosion | gradient clipping, sharply reduce learning rate, validate data |
| val loss drops early then completely plateaus | Learning rate too low or schedule issue | add warm-up, apply cosine schedule |

When models and datasets grow large enough that a single GPU takes days per experiment, training must be split across multiple GPUs. **DistributedDataParallel (DDP)** is PyTorch's standard distributed training mode, replicating the model on each GPU and synchronizing only the gradients computed on separate minibatches:

```python
# Minimal DDP structure (launch with torchrun)
import os
import torch
import torch.distributed as dist
from torch.nn.parallel import DistributedDataParallel as DDP

dist.init_process_group("nccl")
local_rank = int(os.environ["LOCAL_RANK"])
torch.cuda.set_device(local_rank)
model = model.to(local_rank)
model = DDP(model, device_ids=[local_rank])

# Launch: torchrun --nproc_per_node=4 train.py
```

> **Further reading**
> - [Goyal et al., "Accurate, Large Minibatch SGD" (2017)](https://arxiv.org/abs/1706.02677) — Learning-rate scaling rule for large-scale training.
> - [PyTorch DDP Tutorial](https://docs.pytorch.org/tutorials/intermediate/ddp_tutorial.html) — Official guide to distributed training.
> - [Wightman et al., "ResNet strikes back" (2021)](https://arxiv.org/abs/2110.00476) — Reached 80.4% ImageNet top-1 accuracy with an unchanged ResNet-50 architecture by updating only the training recipe.

> **Exercise**: [Data Augmentation visualization](https://alexjunholee.github.io/robotics-practice/app.html#data_augmentation)
> Inspect interactively how RandAugment, CutMix, and MixUp alter training images and labels.

> **Exercise**: [Learning Rate Schedule visualization](https://alexjunholee.github.io/robotics-practice/app.html#lr_schedule)
> Compare Cosine Annealing and OneCycleLR curves and explore how warm-up and decay parameters shape the schedule.

---

## 10.9 Advanced: Self-Supervised and Contrastive Learning

Operating a robot for even a single day yields tens of thousands of camera frames, yet manually annotating every frame with bounding boxes or pixel masks requires substantial time and cost. **Self-supervised learning** generates supervisory signals directly from the raw image corpus itself so a model can learn useful visual representations without manual labels.

One major branch, **contrastive learning**, trains an encoder with a straightforward principle: two differently augmented views of the same scene (**positive pair**) are pulled closer in embedding space, while views from distinct images (**negative pair**) are pushed apart.

- **SimCLR**: generates two augmented views of each image as a positive pair and treats all remaining images in the same minibatch as negatives. Obtaining enough negatives requires large batch sizes.
- **MoCo (Momentum Contrast)**: maintains a momentum encoder and a separate queue that accumulates embeddings from past batches, enabling comparison against many negatives even at small batch sizes.

Its core objective, the **InfoNCE loss**, casts this attraction and repulsion in the form of a softmax classification loss:

$$\mathcal{L} = -\log \frac{\exp(\text{sim}(z_i, z_j) / \tau)}{\sum_{k=1}^{2N} \mathbb{1}_{[k \neq i]} \exp(\text{sim}(z_i, z_k) / \tau)}$$

Applying two augmentations to each of `N` images in a minibatch produces `2N` embeddings. Here `z_i` and `z_j` are two embeddings derived from the same source image, `sim` is cosine similarity, and `τ` is the temperature controlling the sharpness of the distribution. Minimizing this loss increases the positive-pair similarity in the numerator while lowering the similarities of the many negative pairs summed in the denominator.

Unlike contrastive learning, another family of methods learns representations without negative pairs by masking part of the input and reconstructing it. **Masked Autoencoders (MAE)** randomly mask 75% of a ViT's input patches and train the network to reconstruct the masked pixels from the remaining 25%, adapting BERT's fill-in-the-blank pretraining idea from NLP to vision. Because images have far more spatial redundancy between neighboring pixels than text, masking only a small fraction lets a model fill the gap trivially by copying nearby colors. A 75% masking ratio is needed to force the network to learn structural object representations.

In the original paper, feeding only the unmasked 25% of patches into the heavy encoder sped up pretraining by more than 3×. Still, actual compute savings do not scale strictly linearly with the masking ratio, since attention cost grows superlinearly with token count and the decoder adds work.

**DINOv2**, widely used as a robotics backbone, belongs to the **self-distillation** family. A student and teacher share the same network architecture, and the teacher's weights slowly track the student via an exponential moving average (EMA). Training also has to prevent representation collapse, in which the model outputs the same constant vector for every input. To avoid collapse, the teacher's output undergoes low-temperature **sharpening** and bias-suppressing **centering**. DINO v1 subtracted the mean of teacher outputs, whereas DINOv2 replaced that step with SwAV's Sinkhorn-Knopp centering.

In the DINOv2 paper, the authors froze the self-supervised backbone and evaluated it across benchmarks. They measured ImageNet classification with a linear probe and training-free k-NN, and ADE20K semantic segmentation with linear-probe mIoU. The resulting accuracy was competitive with supervised pretrained models. When citing results, report the evaluation protocol and model size together for a fair comparison.

In practice, you can download a pretrained DINOv2 backbone from HuggingFace, freeze its weights, and train only a lightweight classification head tailored to a small dataset of your own.

```python
from transformers import AutoModel, AutoImageProcessor
import torch.nn as nn

# Load the DINOv2 backbone
processor = AutoImageProcessor.from_pretrained("facebook/dinov2-base")
backbone = AutoModel.from_pretrained("facebook/dinov2-base")

# Freeze the backbone and train only the classification head
for param in backbone.parameters():
    param.requires_grad = False

class MyClassifier(nn.Module):
    def __init__(self, backbone, num_classes):
        super().__init__()
        self.backbone = backbone
        self.head = nn.Linear(768, num_classes)  # DINOv2-base dim = 768

    def forward(self, pixel_values):
        features = self.backbone(pixel_values).last_hidden_state[:, 0]  # CLS token
        return self.head(features)
```

> **Further reading**
> - [Chen et al., "A Simple Framework for Contrastive Learning of Visual Representations (SimCLR)" (2020)](https://arxiv.org/abs/2002.05709) — Representative contrastive learning paper.
> - [He et al., "Masked Autoencoders Are Scalable Vision Learners" (2022)](https://arxiv.org/abs/2111.06377) — The original MAE paper.
> - [Oquab et al., "DINOv2: Learning Robust Visual Features without Supervision" (TMLR 2024)](https://arxiv.org/abs/2304.07193) — The original DINOv2 paper.

---

## 10.10 Advanced: Knowledge Distillation

Self-supervised learning and large-scale pretraining have greatly raised the accuracy of large models, yet networks with hundreds of millions of parameters rarely run in real time on power- and GPU-memory-constrained onboard robot computers. **Knowledge distillation** is a compression technique that transfers a heavy model's capabilities onto edge devices. It trains a smaller, faster **student** model to mimic the rich output signals of a verified larger **teacher** model. For example, MobileSAM distills the heavy image encoder of the Segment Anything Model (SAM) into a much smaller encoder, substantially reducing execution time.

A teacher provides a better training signal than simple ground-truth labels (`hard label`) because its **soft prediction** carries inter-class similarity information. Across the three classes (cat, dog, car), a hard label for a cat image is simply `[1, 0, 0]`, leaving 1 for the target and zeroing out everything else. By contrast, a trained teacher might output `[0.85, 0.10, 0.05]`, conveying the dark knowledge that the image resembles a dog much more closely than a car.

To preserve those small probability differences among non-target classes, divide the logits by a temperature `τ` (`τ > 1`) to flatten the distribution before measuring the difference with KL divergence. The code example below uses `τ = 4`:

$$\mathcal{L}_{KD} = \text{KL}\left(\sigma\left(\frac{z_t}{\tau}\right) \| \sigma\left(\frac{z_s}{\tau}\right)\right)$$

Here `z_t` and `z_s` are the teacher and student logits, and `σ` is the softmax function. During training, this distillation loss is combined as a weighted sum with the hard-label loss against the ground-truth targets:

$$\mathcal{L} = \alpha \cdot \mathcal{L}_{CE}(y, \sigma(z_s)) + (1 - \alpha) \cdot \tau^2 \cdot \mathcal{L}_{KD}$$

Here `y` is the ground-truth label and `α` sets the balance between the two loss terms. Because dividing logits by `τ` reduces the backpropagated gradient magnitude of the soft-target loss by `1/τ^2`, multiplying the second term by `τ^2` restores its balance with the hard-label loss.

When you want the student to match intermediate hidden spatial features as well as final output logits, use **Feature-based Distillation (FitNets)**:

$$\mathcal{L}_{feat} = \|f_t(x) - r(f_s(x))\|^2$$

Here `f_t(x)` and `f_s(x)` are intermediate feature maps from the teacher and student layers for the same input `x`. The projection layer `r` aligns the smaller student feature channels and dimensions to the teacher's. This allows the student to inherit rich intermediate spatial representations that would otherwise be discarded right before the final classifier.

Recent work has applied these ideas to shrink large Vision Foundation Models (VFMs) down to sizes deployable on robots:

| Teacher | Student | Method |
|---------|---------|------|
| SAM (ViT-H) | MobileSAM | Replace the image encoder with a small ViT and distill |
| SAM | FastSAM | Train YOLOv8-seg on a subset of SAM's dataset (SA-1B) |
| DINOv2 ViT-g | DINOv2 ViT-S/B/L | Distill the large model into smaller ViTs from the same family |

The function below implements standard logit-level knowledge distillation combining soft and hard targets in PyTorch:

```python
import torch
import torch.nn.functional as F

def distillation_loss(student_logits, teacher_logits, labels,
                      temperature=4.0, alpha=0.5):
    # Soft target loss (KL divergence)
    soft_loss = F.kl_div(
        F.log_softmax(student_logits / temperature, dim=-1),
        F.softmax(teacher_logits / temperature, dim=-1),
        reduction="batchmean"
    ) * (temperature ** 2)

    # Hard target loss
    hard_loss = F.cross_entropy(student_logits, labels)

    return alpha * hard_loss + (1 - alpha) * soft_loss
```

> **Further reading**
> - [Hinton et al., "Distilling the Knowledge in a Neural Network" (2015)](https://arxiv.org/abs/1503.02531) — The foundational knowledge distillation paper.
> - [Zhang et al., "Faster Segment Anything (MobileSAM)" (2023)](https://arxiv.org/abs/2306.14289) — Practical encoder distillation of SAM.
> - [Romero et al., "FitNets: Hints for Thin Deep Nets" (2015)](https://arxiv.org/abs/1412.6550) — Feature-based intermediate-layer distillation.

---

## 10.11 Advanced: Domain Adaptation

Even after compressing a model and deploying it onto a real robot, a detector that scored 99% accuracy on a lab dataset often drops sharply in front of a sunlit window or an unfamiliar factory floor. This mismatch between training and deployment distributions, whether transferring a simulation-trained model to hardware or an indoor-trained model to outdoor operation, is called **domain shift**. The sim-to-real gap encountered in robotics (see Ch.8 §8.5) is a canonical instance of this problem, and **domain adaptation** develops methods to bridge it.

The problem setup is structured as follows:

- **Source domain `D_s` (labeled)**: simulator-generated data or a prebuilt training dataset
- **Target domain `D_t` (unlabeled or sparsely labeled)**: data from the physical deployment environment where the robot operates
- **Goal**: enable a model trained on `D_s` to maintain its performance on `D_t` despite the distribution shift

In practice, three main approaches are used depending on available data and deployment constraints.

**Domain Randomization**:

Instead of trying to match simulator backgrounds and sensor conditions identically to reality when generating synthetic training data, you vary environment parameters randomly across a wide range:

- **Texture**: randomize wall, floor, and object surface textures on every episode
- **Lighting**: vary light positions, colors, and intensities
- **Camera parameters**: add noise to focal length, mounting pose, and viewing angle
- **Physical parameters**: sample friction coefficients, masses, and inertias across wide ranges

Tobin et al. (2017) showed that if the variations generated in simulation are broad and diverse enough, the real world can be encompassed as one instance within that distribution.

**Adversarial Domain Adaptation**:

If even a small set of unlabeled images can be collected from the real environment, adversarial training can push the feature extractor to learn domain-invariant representations. Alongside the main task classifier, a **domain discriminator** is added to predict whether a given feature comes from simulation (`D_s`) or reality (`D_t`):

```
Input --> Feature Extractor --> [Task Classifier]      --> Task Loss
                              \--> [Domain Discriminator] --> Domain Loss (GRL)
```

A **Gradient Reversal Layer (GRL)** inserted between the two branches passes inputs through unchanged during the forward pass, but flips the sign of gradients returning during backpropagation. As a result, the task classifier trains normally on labeled `D_s` data while the feature extractor updates its weights to keep the domain discriminator from distinguishing `D_s` and `D_t`:

$$\mathcal{L} = \mathcal{L}_{task}(D_s) - \lambda \cdot \mathcal{L}_{domain}(D_s, D_t)$$

Here `λ` balances the two loss terms. As the minus sign indicates, the feature extractor works to increase `L_domain` while the discriminator works to decrease the same `L_domain`, forming a minimax game akin to a GAN. What remains is a representation useful for the task yet stripped of domain-specific cues.

**Test-Time Adaptation (TTA)**:

If deployment conditions continue to change after the model is already on the robot, such as dimming light or rain, **Test-Time Adaptation (TTA)** adjusts the model incrementally using only incoming test batches during inference, without revisiting the training dataset. **TENT** updates only the affine parameters (`weight` and `bias`) of Batch Normalization layers in real time so that target-domain predictions become sharper and prediction entropy drops. **CoTTA** extends this idea to continual settings where the distribution shifts continuously over time.

```python
# Simplified TENT update
model.eval()
model.requires_grad_(False)          # freeze everything first
params = []
for m in model.modules():
    if isinstance(m, nn.BatchNorm2d):
        m.requires_grad_(True)       # re-enable only the BN affine parameters
        m.track_running_stats = False
        m.running_mean = None        # clear the running buffers so batch statistics are used in eval mode
        m.running_var = None
        params += [m.weight, m.bias]

optimizer = optim.SGD(params, lr=1e-4)  # optimize only the BN parameters

# Adaptation at inference time
for batch in test_loader:
    output = model(batch)
    loss = entropy(output)  # minimize prediction entropy
    loss.backward()
    optimizer.step()
    optimizer.zero_grad()
```

**Connection to the Sim-to-Real Gap**:

In practice, teams combine these techniques depending on their goal, available resources, and safety requirements. A typical pipeline follows three steps:

1. Generate diverse synthetic training data in volume via **domain randomization**.
2. Reduce residual distribution mismatch with **adversarial adaptation** on a small amount of data collected in the real robot environment.
3. Track changing field conditions after deployment with **TTA**.

Of course, all three stages need not always be bundled together. Domain randomization alone may suffice before fine-tuning on a small real dataset, and safety-critical robots often disallow TTA so model weights never change after deployment. Ultimately, the right combination depends on both safety constraints and onboard compute budgets.

Pipelines that train task- and dataset-specific models for classification, detection, segmentation, and monocular depth estimation, then compress and adapt them for deployment, already form the backbone of many robot systems. However, collecting new labels and retraining every time a new object appears in the workspace scales poorly. Ch.11 turns to VFMs, which pretrain on internet-scale data to recognize and segment novel objects and scenes directly without additional training (zero-shot).

> **Further reading**
> - [Tobin et al., "Domain Randomization for Transferring Deep Neural Networks from Simulation to the Real World" (2017)](https://arxiv.org/abs/1703.06907) — The original domain randomization paper.
> - [Ganin et al., "Domain-Adversarial Training of Neural Networks" (2016)](https://arxiv.org/abs/1505.07818) — Adversarial domain adaptation paper using GRL (JMLR).
> - [Wang et al., "TENT: Fully Test-Time Adaptation by Entropy Minimization" (2021)](https://arxiv.org/abs/2006.10726) — The original TENT paper (ICLR 2021).
> - [Wen et al., "FoundationPose: Unified 6D Pose Estimation and Tracking of Novel Objects" (CVPR 2024, arXiv:2312.08344)](https://arxiv.org/abs/2312.08344) — Estimates and tracks 6D poses of novel objects using only a CAD model or a few reference images.

---

> **Technical Timeline: Deep Learning for Perception**
> - **2012**: AlexNet won the ILSVRC 2012 classification challenge with a top-5 error rate of 15.3%, well ahead of second place (26.2%), accelerating the shift from hand-crafted features to learned features.
> - **2014–2016**: VGGNet, GoogLeNet, and ResNet appeared. ResNet (CVPR 2016) trained a 152-layer network using residual connections. Faster R-CNN (2015) and YOLO (CVPR 2016) sped up object detection.
> - **2017**: "Attention Is All You Need" introduced the Transformer, initially for machine translation.
> - **2020–2021**: DETR (2020) applied Transformers to object detection. ViT (ICLR 2021) processed images as patch sequences. The original Swin Transformer (2021) paper reported higher scores than comparison models on COCO and ADE20K at the time.
> - **2022–2023**: ConvNeXt (2022) showed that CNNs can achieve performance comparable to ViTs. Segment Anything (SAM, 2023) segments prompt-indicated objects regardless of category. The DINOv2 (arXiv 2023, TMLR 2024) paper evaluated frozen backbones on depth estimation in addition to classification and semantic segmentation (§10.9).
