# Dataset attribution and licence

The images, depth maps, masks, calibration and reference trajectories in `data/vkitti` and `data/kitti` are adaptations of their respective source datasets. They are provided under **Creative Commons Attribution–NonCommercial–ShareAlike 3.0**: [licence summary](https://creativecommons.org/licenses/by-nc-sa/3.0/) · [legal code](https://creativecommons.org/licenses/by-nc-sa/3.0/legalcode).

Attribution must be retained; commercial use is not permitted by this dataset licence; redistributed adaptations must use the same licence. This notice covers the source data and adapted data files. It does not assert ownership of the original data or imply publisher endorsement of this assignment.

## Virtual KITTI 2.0.3

Originator: **Naver Corporation / NAVER LABS Europe**. Virtual KITTI 2 is an adaptation of Xerox's Virtual KITTI dataset. Copyright in Virtual KITTI 2 belongs to Naver Corporation.

Source: [Virtual KITTI 2 publisher page](https://europe.naverlabs.com/proxy-virtual-worlds-vkitti-2/).

Requested research citations:

1. Yohann Cabon, Naila Murray, Martin Humenberger. *Virtual KITTI 2*. arXiv:2001.10773, 2020.
2. Adrien Gaidon, Qiao Wang, Yohann Cabon, Eleonora Vig. *Virtual Worlds as Proxy for Multi-Object Tracking Analysis*. CVPR, 2016, pp. 4340–4349.

Changes: selected Scene01/clone frames 150–300 at stride 2 (76 pairs); resampled both RGB images and source depth/instance labels to width 640; converted depth centimetres to metres; derived mapping masks that retain source-annotated stationary vehicles and exclude moving/unknown vehicle tracks and invalid/saturated sky; inverted and rebased source camera extrinsics. Exact original members and SHA-256 checksums are recorded in `vkitti/manifest.json`; the mapping rule and source motion checks are in `vkitti/source/motion_mask_rule.json`.

## KITTI odometry sequence 00

Originators: **Andreas Geiger, Philip Lenz, Christoph Stiller, Raquel Urtasun and the KITTI contributors**, Karlsruhe Institute of Technology and Toyota Technological Institute at Chicago.

Sources: [KITTI copyright and citation page](https://www.cvlibs.net/datasets/kitti/), [odometry benchmark](https://www.cvlibs.net/datasets/kitti/eval_odometry.php).

Requested research citation: Andreas Geiger, Philip Lenz, Raquel Urtasun. *Are We Ready for Autonomous Driving? The KITTI Vision Benchmark Suite*. CVPR, 2012.

Changes: selected colour camera 2/3 frames 0–190 at stride 2 (96 pairs); applied common additional calibrated rectification and resized to width 640; converted camera-0 reference poses to the resulting left camera and rebased them. Supplied approximate moving-rider masks are instructor preprocessing for map accumulation only. Exact original members and SHA-256 checksums are recorded in `kitti/manifest.json`. No real stereo depth ground truth or complete semantic ground truth is included.
