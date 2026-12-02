# Ch.11 — Vision Foundation Models (VFM)


Most perception models in Ch.10 are trained for a specific dataset and task. Yet homes, warehouses, and outdoor sites where robots actually operate constantly present objects, lighting, and backgrounds never seen during training. Collecting fresh data, labeling it, and retraining a model every time the environment changes cannot keep up with those shifts. Vision foundation models (VFMs) overcome this limit by pretraining visual representations on internet-scale data and transferring them directly to diverse downstream tasks.

---

## 11.1 What Is a Foundation Model?

A **foundation model** is a general-purpose model pretrained on large-scale data and applied broadly across downstream tasks. Conventional task-specific models require repeating data collection, labeling, and retraining from scratch whenever target objects or working environments change. Foundation models instead reuse representations that already capture rich visual structure, cutting adaptation cost sharply. Still, whether a model performs well right away on unfamiliar objects or new environments depends on its architecture and the domain gap. In research and practice, therefore, zero-shot performance evaluated without additional training is reported separately from performance after fine-tuning on a small amount of domain data.

Four main traits summarize vision foundation models that handle multiple tasks from a single pretraining run:

- **Scale**: vast numbers of parameters, ranging from hundreds of millions to billions.
- **Pretraining**: learns general-purpose representations from tens of millions to hundreds of millions of images or image-text pairs.
- **Zero-shot / Few-shot adaptation**: solves new tasks without extra training or with only a few examples.
- **General transfer**: transfers learned representations across classification, segmentation, robot control, and 3D reconstruction.

When scaling models and data, **scaling laws** provide an empirical guide to how much performance improves for a given increase in scale. They describe the power-law relationship linking model size, training dataset size, and compute to test performance (Kaplan et al., 2020; Zhai et al., 2022 for ViT). These empirical laws also serve as a design reference when sizing large models such as GPT, CLIP, and SAM. In particular, Hoffmann et al. (2022) reported that achieving maximum performance within a fixed compute budget requires scaling model parameters and training tokens in similar proportion rather than enlarging the model alone.

> **Further reading**
> - [Bommasani et al., "On the Opportunities and Risks of Foundation Models" (2021)](https://arxiv.org/abs/2108.07258) — Stanford report that defined the term "foundation model".
> - [Two Minute Papers — videos on foundation models](https://www.youtube.com/@TwoMinutePapers) — a channel that briefly introduces VFM research results.
> - [HuggingFace Model Hub](https://huggingface.co/models) — a public repository for downloading and using pretrained models directly.

---

## 11.2 Major VFMs

In deployed robotics systems, practitioners select or combine representative foundation models by role rather than solving every problem with a single model. DINOv2 extracts general-purpose visual representations, SAM segments objects specified by a prompt, and CLIP connects images and natural language in a shared space. Depth Anything estimates relative depth from a single image, and GroundingDINO localizes objects from text queries alone.

### 11.2.1 DINOv2

DINOv2 is a self-supervised Vision Transformer (ViT) released by Meta in 2023. Even though it trains solely on 142M curated images (LVD-142M) without human labels, keeping its backbone completely frozen and adding only a light linear layer solves classification, segmentation, and depth estimation. In robotics, its dense features extracted per image patch draw particular attention: even on blank walls or uniform floors where classical keypoints are scarce, patch-level visual context remains clear and improves tracking stability in SLAM and visual odometry.

This representation quality stems from DINOv2's training objective and output structure:

- **Training objective**: combines DINO self-distillation with iBOT masked image modeling, plus KoLeo regularization so feature vectors spread evenly across the embedding space instead of collapsing.
- **Frozen backbone**: transfers directly to multiple downstream tasks with the pretrained backbone kept frozen.
- **Per-patch dense features**: outputs fine-grained visual feature vectors for every patch in addition to a global image summary.

Thanks to these properties, DINOv2 is used across image retrieval, linear-probe semantic segmentation, SLAM/VO feature matching, and feature-extraction backbones for 3D reconstruction pipelines. The HuggingFace code below inspects the tensor structure DINOv2 produces from a single image:

```python
import torch
from transformers import AutoModel, AutoImageProcessor

processor = AutoImageProcessor.from_pretrained('facebook/dinov2-base')
model = AutoModel.from_pretrained('facebook/dinov2-base')

inputs = processor(images=image, return_tensors="pt")
outputs = model(**inputs)
features = outputs.last_hidden_state  # (1, num_patches+1, 768): CLS + patch features
```

In the output tensor `last_hidden_state`, index 0 is the `[CLS]` token compressing global image context for image classification or whole-scene retrieval. The remaining tokens carry local features for each image patch, ready for dense prediction tasks such as pixel-level segmentation or feature matching across two viewpoints.

> **Further reading**
> - [Oquab et al., "DINOv2: Learning Robust Visual Features without Supervision" (TMLR 2024)](https://arxiv.org/abs/2304.07193) — the original DINOv2 paper.
> - [DINOv2 GitHub](https://github.com/facebookresearch/dinov2) — official code and pretrained models.
> - [HuggingFace — DINOv2](https://huggingface.co/docs/transformers/model_doc/dinov2) — ready to use on HuggingFace.
> - [Yannic Kilcher — DINO explained](https://www.youtube.com/watch?v=h3ij3F3cPIk) — explains self-distillation in DINOv1, which DINOv2 also uses.

### 11.2.2 SAM (Segment Anything Model)

A semantic segmentation model trained only on "chair, table, person" cannot isolate a "cup" sitting in front of it, because it cannot label anything outside its training vocabulary. **SAM** breaks past that constraint through **promptable segmentation**: given a point, bounding box, or rough mask indicating "the object at this location," the model carves out the object's boundary. Although the original paper explored text prompts as a proof of concept, public checkpoints and the official API take only points, boxes, and masks. Text-driven segmentation therefore pairs GroundingDINO (§11.2.5) to convert text into bounding boxes before passing them to SAM.

SAM separates object boundaries accurately without knowing class names because it trained on 1.1B class-agnostic masks. As a result, a robot tasked with picking up an unseen object can obtain an object mask without additional training. Still, segmentation accuracy drops in domains whose visual distribution diverges sharply from natural photos, such as medical or satellite imagery (§11.5).

To maintain interactive prompt speeds, SAM splits inference into three components:

- **Image Encoder**: runs a heavy ViT once to encode the image into a feature map.
- **Prompt Encoder**: converts user-supplied point, box, or mask prompts into lightweight embedding vectors.
- **Mask Decoder**: a lightweight decoder that combines image features and prompt embeddings to generate the final segmentation mask immediately.

**SAM2** unifies still images and video under a single architecture and runs 6x faster on image segmentation than the original SAM according to its paper. Marking an object once with a point or box in the first frame tracks and segments it through the rest of the video, making it especially useful for robotic manipulation of moving objects in real time.

The code below shows the basic workflow for passing an image and a single foreground point coordinate to SAM to obtain a mask:

```python
import numpy as np
from segment_anything import sam_model_registry, SamPredictor

sam = sam_model_registry["vit_h"](checkpoint="sam_vit_h.pth")
predictor = SamPredictor(sam)

predictor.set_image(image)
masks, scores, logits = predictor.predict(
    point_coords=np.array([[500, 375]]),
    point_labels=np.array([1]),  # 1: foreground
    multimask_output=True,
)
```

Clicking a single point can be ambiguous: for instance, whether the click targets only a hat or the entire person. Setting `multimask_output=True` returns three candidate masks corresponding to whole object, part, and sub-part, while `scores` holds the quality estimate (predicted IoU) for each mask. In practice, pipelines either add prompts to resolve the ambiguity or compare both the scores and sizes of the three candidates to pick the desired region.

> **Further reading**
> - [Kirillov et al., "Segment Anything" (2023)](https://arxiv.org/abs/2304.02643) — the original SAM paper.
> - [Ravi et al., "SAM 2: Segment Anything in Images and Videos" (2024)](https://arxiv.org/abs/2408.00714) — the original SAM2 paper. Extension to video segmentation.
> - [Segment Anything GitHub](https://github.com/facebookresearch/segment-anything) — official code.
> - [Segment Anything Explained](https://www.youtube.com/watch?v=KRAJd4_rNrc) — understand SAM's architecture and impact.
> - [HuggingFace — SAM](https://huggingface.co/docs/transformers/model_doc/sam) — ready to use on HuggingFace.

> **Exercise**: [SAM2 Interactive Segmentation](https://alexjunholee.github.io/robotics-practice/app.html#hf_sam)
> Try prompt-based segmentation on images using the SAM2 model directly (HuggingFace Space).

### 11.2.3 CLIP

DINOv2 and SAM capture visual structure and object boundaries well, but giving a robot verbal instructions such as "find the red mug on that wooden table" requires a model that links images and language. **Contrastive Language-Image Pre-training (CLIP)** solves this by placing images and text side by side in a shared vision-language embedding space.

Where earlier image classifiers selected from a closed set of predefined categories, CLIP changes the formulation entirely. Trained with contrastive learning on 400M image-text pairs, it pulls matching images and captions closer together while pushing unrelated pairs apart. Without a fixed label dictionary, it can retrieve or classify images from free-form natural-language phrases such as `"red mug on a wooden table"`. In robotics, CLIP is widely used for:

- Zero-shot image classification without additional training
- Natural-language image-text retrieval
- Text and image encoders for open-vocabulary object detection models

The code below shows how CLIP computes similarities between an image and candidate text descriptions:

```python
import clip
import torch
from PIL import Image

model, preprocess = clip.load("ViT-B/32", device="cuda")

image = preprocess(Image.open("image.jpg")).unsqueeze(0).to("cuda")
text = clip.tokenize(["a dog", "a cat", "a car"]).to("cuda")

with torch.no_grad():
    image_features = model.encode_image(image)
    text_features = model.encode_text(text)

    # CLIP only yields a cosine similarity if both features are L2-normalized before the inner product
    image_features /= image_features.norm(dim=-1, keepdim=True)
    text_features /= text_features.norm(dim=-1, keepdim=True)
    similarity = (100.0 * image_features @ text_features.T).softmax(dim=-1)  # 100.0 ≈ model.logit_scale.exp(), the learned temperature scale
    print(similarity)  # similarity between each text and the image
```

Here `@` denotes matrix multiplication. L2-normalizing both image features and text features to unit length before taking their inner product yields the cosine similarity between the two vectors. Multiplying by the learned temperature scale (`100.0` in the code above) and applying softmax across the text candidates produces zero-shot classification probabilities indicating how well the image matches each description. Skipping the normalization step mixes vector norms into the scores instead of measuring directional similarity and distorts the result.

> **Further reading**
> - [Radford et al., "Learning Transferable Visual Models From Natural Language Supervision" (2021)](https://arxiv.org/abs/2103.00020) — the original CLIP paper.
> - [OpenAI CLIP GitHub](https://github.com/openai/CLIP) — official code and pretrained models.
> - [Yannic Kilcher — CLIP explained](https://www.youtube.com/watch?v=T9XSU0pKX2E) — a clear walk-through of the CLIP idea.
> - [HuggingFace — CLIP](https://huggingface.co/docs/transformers/model_doc/clip) — use various CLIP variants on HuggingFace.

### 11.2.4 Depth Anything

Even when a robot spots an object and identifies its name, a single camera image alone cannot immediately tell whether the object sits 50 cm away within reach or 5 m away across the room. **Depth Anything** is a foundation model that estimates relative depth (monocular depth) from a single RGB image.

The model learned broad visual depth cues by combining 1.5M images with ground-truth depth labels and 62M unlabeled images. In the original paper, it demonstrated strong zero-shot depth estimation across diverse unseen datasets, including indoor (NYU) and outdoor (KITTI) benchmarks. Accuracy still degrades in specialized environments far outside the training distribution, such as endoscopic or turbid underwater scenes.

Across versions, practical usability improved as well. Both V1 and V2 released separate **metric depth** models: V1 fine-tuned on NYUv2 and KITTI, and V2 fine-tuned on the high-precision synthetic datasets Hypersim (indoor) and Virtual KITTI 2 (outdoor). In particular, V2 retrained its teacher model on synthetic images free of real sensor noise, substantially improving relative-depth precision on thin structures and near object boundaries.

Applying Depth Anything to a robotic system requires one key distinction. Standard relative-depth models order which objects sit in front or behind, but do not recover physical scale in meters (m). Control loops that directly need physical distances, such as collision avoidance or robotic arm grasping, must therefore use a metric-depth model or perform separate scale calibration.

> **Further reading**
> - [Yang et al., "Depth Anything: Unleashing the Power of Large-Scale Unlabeled Data" (2024)](https://arxiv.org/abs/2401.10891) — the original Depth Anything paper.
> - [Yang et al., "Depth Anything V2" (2024)](https://arxiv.org/abs/2406.09414) — the original V2 paper; adds metric depth support.
> - [Depth Anything GitHub](https://github.com/LiheYoung/Depth-Anything) — official code.
> - [HuggingFace — Depth Anything](https://huggingface.co/docs/transformers/model_doc/depth_anything) — ready to use on HuggingFace.

> **Exercise**: [Depth Anything V2](https://alexjunholee.github.io/robotics-practice/app.html#hf_depth)
> Try the Depth Anything V2 model to estimate depth from images directly (HuggingFace Space).

### 11.2.5 GroundingDINO

CLIP connects an entire image to a sentence without drawing a tight box around where the object sits, while SAM carves out objects cleanly but first needs a point or box indicating the location. **GroundingDINO**, from the open-vocabulary object detection family, bridges that gap.

Traditional closed-set detectors such as YOLO and Faster R-CNN detect only the object categories baked into their training set. GroundingDINO instead takes an image alongside a free-form text query and returns bounding boxes for the matching regions. It handles modified phrases such as `"red cup"` directly, and adding a new object class requires no surgery on the output head or retraining.

```
Input: image + "person. car. traffic light."
Output: bounding boxes for the corresponding objects
```

Thanks to this capability, robotics workflows frequently use the **Grounded-SAM** pipeline combining GroundingDINO and SAM. GroundingDINO first finds the bounding box matching a text query such as `"red cup"`, and SAM takes that box as a prompt to generate a pixel-accurate mask for the object. Combining that mask with a depth image yields a 3D target region that a robotic manipulation pipeline can grasp directly.

> **Further reading**
> - [Liu et al., "Grounding DINO: Marrying DINO with Grounded Pre-Training for Open-Set Object Detection" (2023)](https://arxiv.org/abs/2303.05499) — the original GroundingDINO paper.
> - [Grounded-SAM GitHub](https://github.com/IDEA-Research/Grounded-Segment-Anything) — text-based detection+segmentation pipeline.
> - [HuggingFace — Grounding DINO](https://huggingface.co/docs/transformers/model_doc/grounding-dino) — use on HuggingFace.

> **Exercise**: [Grounding DINO Demo](https://alexjunholee.github.io/robotics-practice/app.html#hf_grounding_dino)
> Try open-vocabulary detection that finds arbitrary objects in images from text prompts (HuggingFace Space).

---

## 11.3 Spatial AI Applications of VFMs

In deployed Spatial AI robotics systems, these five models are commonly combined in four integration patterns.

The first is open-vocabulary scene understanding. In unpredictable living spaces such as homes or offices, robots encounter many objects absent from any predefined catalog. Combining CLIP, GroundingDINO, and SAM lets a system recognize objects freely without a fixed class list and build pipelines that navigate to a target location from natural-language commands such as `"navigate to the red chair"`.

A similar principle enables zero-shot semantic segmentation. Instead of collecting fresh pixel-level labels whenever entering a new worksite, the pipeline uses SAM to extract boundary masks for all objects in the scene, crops each masked region, and assigns a class name or description with CLIP.

Another common pattern is **dense features for SLAM**, which improves geometric tracking stability. Classical SLAM relies on local keypoints such as ORB or SIFT and easily loses track in textureless regions. Feeding DINOv2's dense features into the keypoint extraction and matching stage incorporates broader visual context and semantic cues around each pixel, keeping SLAM tracking robust in difficult scenes.

Finally, 3D scene understanding lifts semantic information from 2D VFM outputs into 3D space. CLIP or DINOv2 features extracted across multiple viewpoints are projected and embedded into 3D map representations such as NeRF, 3D Gaussian Splatting (3DGS), or 3D scene graphs. With semantics stored in the 3D map, a robot can locate 3D coordinates directly from a text query such as "where is the chair in this space?". LERF, LangSplat, and ConceptGraphs are representative systems built on this idea.

> **Further reading**
> - [Kerr et al., "LERF: Language Embedded Radiance Fields" (2023)](https://arxiv.org/abs/2303.09553) — trains CLIP features alongside NeRF to locate 3D positions from text.
> - [Tschernezki et al., "Neural Feature Fusion Fields: 3D Distillation of Self-Supervised 2D Image Representations" (2022)](https://arxiv.org/abs/2209.03494) — early work distilling 2D self-supervised features into a 3D representation.
> - [Papers With Code — 3D Scene Understanding](https://paperswithcode.com/task/3d-scene-understanding) — Papers With Code shut down in 2025 (Ch.20 §20.4); this URL now redirects to Hugging Face's trending papers list.

---

## 11.4 Lightweight Models and Edge Deployment

No matter how versatile a VFM is, it stays unusable in the field if it misses deadlines on a robot's limited onboard computer. Holding hundreds of millions of parameters gives these models a large memory footprint and heavy compute load. Even a ViT-B-class model runs comfortably on a desktop workstation GPU, whereas a field robot must share a tight power and memory budget with control, path planning, and sensor processing. Required frame rates and latency budgets also vary widely across tasks, from object search and map updates to high-rate manipulation. Meeting those real-time constraints calls for model compression and edge deployment optimization.

Three primary compression techniques trade off accuracy, engineering effort, and runtime speedup in different ways:

| Technique | Description |
|------|------|
| Quantization | lower numerical precision from FP32 to INT8/INT4 |
| Pruning | remove weights with small contributions |
| Distillation | train a small model to match a large model's outputs |

Ordered from easiest to apply, each technique brings distinct trade-offs. **Quantization** is the simplest starting point because it lowers the numerical precision of weights and activations without altering the network architecture. **Pruning** first requires a criterion for deciding which weights to drop. Even then, hardware compute drops only under structured pruning, which removes whole channels or blocks rather than deleting individual weights sparsely. **Distillation** achieves the highest compression ratios by designing a smaller, faster student architecture from scratch, at the cost of training that student separately.

In robotics, practitioners also frequently adopt pre-compressed **lightweight VFMs**. Within the SAM family, **FastSAM**, **MobileSAM**, and **EfficientViT-SAM** are widely used. FastSAM replaces SAM's segmentation pipeline with a YOLOv8-seg architecture for much higher speed. MobileSAM distills SAM by swapping its heavy image encoder for a small ViT, whereas EfficientViT-SAM replaces the encoder with an EfficientViT backbone.

After compressing a model, running it at maximum speed on an embedded robot board requires an inference engine. Major edge deployment runtimes include **TensorRT**, **ONNX Runtime**, and **TFLite** (renamed **LiteRT** in September 2024). TensorRT fuses graphs and optimizes numerical precision for NVIDIA GPUs, ONNX Runtime executes ONNX-format models consistently across diverse hardware and operating systems, and TFLite targets mobile and embedded devices. Below is a typical conversion workflow that exports a PyTorch model to ONNX and compiles a TensorRT engine:

```python
# TensorRT conversion example (PyTorch → ONNX → TensorRT)
import torch

# 1. Export to ONNX
torch.onnx.export(model, dummy_input, "model.onnx")

# 2. Convert to TensorRT (using trtexec)
# trtexec --onnx=model.onnx --saveEngine=model.trt --fp16
```

On NVIDIA Jetson platforms, using TensorRT as the inference backend in this way is standard. However, actual gains and losses in latency, memory usage, and task accuracy under FP16 or INT8 vary widely. They depend heavily on the model's compute graph, input resolution, batch size, Jetson power mode, and TensorRT or CUDA versions. Rather than relying on spec-sheet numbers alone, benchmark directly on the target deployment hardware against an FP32 baseline using the same validation set. When using INT8 quantization, calibrate activation scales using representative data from the deployment input distribution and recheck whether accuracy drops.

> **Further reading**
> - [NVIDIA TensorRT documentation](https://docs.nvidia.com/deeplearning/tensorrt/) — TensorRT usage and optimization guide.
> - [ONNX Runtime](https://onnxruntime.ai/) — inference engine used across multiple platforms.
> - [MobileSAM GitHub](https://github.com/ChaoningZhang/MobileSAM) — SAM compressed for mobile devices.
> - [FastSAM GitHub](https://github.com/CASIA-LMC-Lab/FastSAM) — YOLO-based replacement for SAM.
> - [NVIDIA Jetson Tutorials](https://developer.nvidia.com/embedded/learn/tutorials) — collection of Jetson tutorials.

---

## 11.5 Advanced: VFM Fine-tuning and Adaptation

Even after compressing a VFM for deployment on a robot, zero-shot performance can fall short in specialized environments whose image distribution diverges sharply from internet natural images. Updating all hundreds of millions of parameters via full fine-tuning, however, demands excessive GPU memory and labeled data. **Parameter-efficient fine-tuning (PEFT)** resolves this tradeoff by updating only a tiny fraction of parameters while approaching full fine-tuning accuracy.

The table below compares adaptation strategies across training cost and performance:

| Strategy | Fraction of trained params | Performance | GPU memory | Application difficulty |
|------|-------------------|------|-----------|------------|
| Full fine-tuning | 100% | best (given enough data) | very high | low |
| Linear probing | <1% (head only) | low | low | very low |
| LoRA | 0.1~1% | high | low | moderate |
| Adapter | 1~5% | high | moderate | moderate |
| Prompt tuning | <0.1% | moderate | low | high |

Among these methods, **Low-Rank Adaptation (LoRA)** is the most widely used. LoRA keeps the large pretrained weight matrix $\mathbf{W}$ frozen and, instead of learning the full weight update directly, approximates it as the product of two thin low-rank matrices:

$$\mathbf{W}' = \mathbf{W} + \Delta\mathbf{W} = \mathbf{W} + \mathbf{B}\mathbf{A}$$

Here, for $\mathbf{W} \in \mathbb{R}^{d \times d}$, the factor matrices have shapes $\mathbf{B} \in \mathbb{R}^{d \times r}$ and $\mathbf{A} \in \mathbb{R}^{r \times d}$, with the rank chosen much smaller than the dimension ($r \ll d$). Factoring the update this way requires training only $2dr$ parameters instead of all $d^2$ parameters of $\mathbf{W}$: for $d = 768$ and $r = 8$, trainable parameters drop from 589,824 to 12,288, or roughly 2%.

Using HuggingFace's `peft` library, LoRA attaches to attention layers of a ViT model such as DINOv2 in a few lines of code:

```python
from peft import LoraConfig, get_peft_model
from transformers import AutoModelForImageClassification

# Load the base model
model = AutoModelForImageClassification.from_pretrained(
    "facebook/dinov2-base",
    num_labels=10
)

# LoRA configuration
lora_config = LoraConfig(
    r=16,                      # rank (low-rank matrix dimension)
    lora_alpha=32,             # scaling factor
    target_modules=["query", "value"],  # apply only to attention Q, V
    lora_dropout=0.1,
    bias="none",
)

# Create the PEFT model
model = get_peft_model(model, lora_config)
model.print_trainable_parameters()
# Example output: trainable params: 589,824 || all params: 87,185,674 || trainable%: 0.68%
```

**Adapter** is a method frequently compared with LoRA. It inserts a small bottleneck layer inside each Transformer block that briefly projects features down to a lower dimension and back up, training only this adapter layer while keeping the original weights frozen.

```
Input → [Frozen Attention] → [Adapter: down_proj → ReLU → up_proj] → [Frozen FFN] → Output
```

The two techniques differ clearly in inference speed. LoRA can merge $\mathbf{B}\mathbf{A}$ directly into the original weights $\mathbf{W}$ after training, adding zero extra computation at inference time. By contrast, an Adapter adds new layers in series along the network path, slightly increasing inference latency.

To reduce trainable parameters even further, **Prompt Tuning** leaves the model weights untouched and prepends learnable virtual tokens at the input stage, optimizing only those tokens. The representative method in vision, **Visual Prompt Tuning (VPT)**, comes in two variants: VPT-Shallow attaches prompt tokens only to the input of the first layer, whereas VPT-Deep inserts tokens into the input of every ViT layer. Among the methods in the table above, VPT has the fewest trainable parameters.

For models with specialized architectures such as SAM, domain adaptation works slightly differently. Adapting SAM to a new domain either automates how prompts are generated or fine-tunes the image encoder that extracts core features:

1. **Grid prompt**: lay an N×N grid over the image and feed each grid point as a point prompt to segment all objects exhaustively.
2. **Learned prompt generator**: train a small auxiliary network that takes the image and predicts valid point or box prompts automatically.
3. **LoRA + SAM**: attach LoRA to the heavy image encoder to learn visual features suited to the new domain while updating the parameter-light mask decoder directly.

The code below shows a conceptual example applying LoRA to SAM's image encoder while setting the lightweight mask decoder to full training:

```python
# SAM + LoRA application example (conceptual)
from segment_anything import sam_model_registry
from peft import LoraConfig, get_peft_model

sam = sam_model_registry["vit_b"](checkpoint="sam_vit_b.pth")

# Apply LoRA only to the image encoder
lora_config = LoraConfig(
    r=4,
    lora_alpha=8,
    target_modules=["qkv"],  # SAM attention qkv projection
)

sam.image_encoder = get_peft_model(sam.image_encoder, lora_config)
# Full fine-tuning for the mask decoder (since it has few parameters)
for param in sam.mask_decoder.parameters():
    param.requires_grad = True
```

To select the method best suited to a target robot environment among these adaptation techniques, compare performance under a fair **evaluation protocol**:

| Protocol | Description | Purpose of comparison |
|---------|------|----------|
| Zero-shot | evaluate directly without training | check how well it performs without extra training |
| Few-shot (1/5/10-shot) | train with a few samples per class | compare performance with small data |
| Full fine-tune | train all parameters on the full training set | check performance upper bound |
| PEFT (LoRA, etc.) | train only a subset of parameters | trade-off between training cost and performance |

For a fair comparison across methods, hold the backbone model, data split, and augmentation conditions identical. In few-shot evaluation on tiny datasets, scores fluctuate heavily depending on which samples the random seed draws. Report the mean and standard deviation across at least 3–5 repeated runs.

VFMs along with these compression and adaptation techniques enable a robot to recognize and segment objects and scenes accurately even in unfamiliar environments. Yet completing physical tasks requires turning perception into motion: reaching with an arm or driving wheels. Vision-Language-Action (VLA) models and embodied AI, which connect visual and language understanding directly to physical robot actions, are the subject of Ch.12.

> **Further reading**
> - [Hu et al., "LoRA: Low-Rank Adaptation of Large Language Models" (2022)](https://arxiv.org/abs/2106.09685) — the original LoRA paper (for LLMs, but the same approach applies to ViT attention layers).
> - [HuggingFace PEFT library](https://github.com/huggingface/peft) — implementations of LoRA, Adapter, and other PEFT methods.
> - [Chen et al., "SAM Fails to Segment Anything? — SAM-Adapter" (2023)](https://arxiv.org/abs/2304.09148) — a case study of SAM domain adaptation.

---

> **Technical Timeline: Vision Foundation Models**
> - **2021**: OpenAI released CLIP (§11.2.3). In the same year, DINO (ICCV 2021) reported that object boundaries emerge in the attention maps of self-supervised ViTs.
> - **2022**: Masked image modeling pretraining methods such as MAE (CVPR 2022) appeared.
> - **2023**: SAM, trained on 11M images (§11.2.2), and DINOv2 were both released. Florence-2, which handles multiple vision tasks via text prompts, appeared on arXiv in November 2023 and was published at CVPR 2024.
> - **2024**: SAM2 for video segmentation and Depth Anything V2 were released.
> - **2025**: Meta released DINOv3 in August, self-supervised on 1.7B images, and SAM 3 in November. SAM 3 segments and tracks all instances of a concept specified by a short noun phrase or exemplar image across images and video.
> - **Robot perception**: Systems such as NLMap and ConceptGraphs combine outputs from models like CLIP and SAM for open-vocabulary recognition. When deploying onto robots, latency and accuracy of lightweight variants such as FastSAM and MobileSAM are benchmarked together.
