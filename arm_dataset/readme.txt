双臂抱箱构型预测
================

输入为 moveit_base_link 坐标系下的箱中心 XYZ（米），箱体姿态固定。
先用 MLP 判断可行性，再由 XYZ 条件扩散模型生成 14 维构型，最后用每个构型和 XYZ
预测六阶段腰部联动编码。训练与预测流程图见 training_flow.svg。

一、训练集占比

默认按 3 cm × 3 cm × 3 cm 空间块划分，训练、验证、测试的比例为 80% / 10% / 10%。
train.py 的 split() 用随机种子 42 打乱空间块，同一块的记录全部进入同一个集合。
每块的样本数和有解率不同，因此实际样本占比略有差异。

当前 pick2.json 的划分结果（--seed 42）

集合      空间块    分类器样本（占全部）    联动和扩散样本（占全部有解）    负样本
训练集      368       7,100（80.36%）          5,442（81.95%）             1,658
验证集       46         878（ 9.94%）            631（ 9.50%）               247
测试集       46         857（ 9.70%）            568（ 8.55%）               289
合计        460       8,835（100%）            6,641（100%）              2,194

分类器使用训练集全部 7,100 条记录。联动损失和扩散模型只使用其中 5,442 条有解记录。
false 表示采集时未找到方案，负样本中包含 175 条耗时至少 100 秒的超时记录。
验证集用于选择模型和分类阈值，测试集用于最终评估。更换数据或种子后需重新统计。

二、训练命令

    conda activate env_RSB
    cd /home/yu2/IL/cd/arm_dataset

以下两种方式任选一种。已有首版模型时，可复用原有分类器和 XYZ 条件扩散模型，
只训练 17 维输入的联动 GRU。请使用与首版相同的数据和种子。

    python train.py --reuse-base checkpoints --waist-epochs 200

首版 checkpoints/ 中应有 classifier.pt、diffusion.pt、coverage.npy 和 normalization.json。
程序核对采集位置、划分种子、坐标系、关节顺序、归一化参数及权重形状。
runs/waist_gru/ 中的旧模型以 XYZ 和六位编码为扩散条件，不能用于 --reuse-base。

从头训练三个独立模型时运行

    python train.py --cls-epochs 200 --epochs 500 --waist-epochs 200 --batch-size 128 --seed 42

两种方式默认都写入 runs/xyz_joint_gru/。重复运行会更新该目录，保留其他实验可用
--output runs/exp02。复用的权重也会随 GRU 一起保存，预测不再依赖首版目录。

三、网络与默认参数

任务               可行性 MLP           条件扩散 DDPM            自回归 GRU
训练样本           全部                 有解                     有解
输入               XYZ                  XYZ、带噪构型、时间步     XYZ + 实测构型
输出               可行性对数几率        14 维噪声                六位联动编码
训练轮数           200                  500                      200
学习率             0.001                0.0002                   0.001
损失函数           BCE                  MSE                      六阶段 BCE

- 均使用 AdamW、批大小 128、随机种子 42，默认优先 CUDA。各模型独立按最低验证损失
  选权重。XYZ 只用训练集均值和标准差标准化，14 轴按限位归一化到 [-1, 1]。
- 可行性 MLP 为 3 → 128 → 256 → 128 → 1，SiLU 激活。阈值按验证集最高 F1 选择。
- DDPM 的条件只有 XYZ。去噪网络含 4 个 256 维残差块，时间编码 64 维，余弦噪声
  调度共 1,000 步。使用 EMA 0.999，默认用 DDIM 去噪 20 步生成 8 组构型。
- GRU 使用标准化 XYZ 和归一化构型拼接的 17 维向量。MLP 为 17 → 128 → 128，
  首层后 Dropout 0.1，输出作为单层 GRU 初始隐藏状态。上一位与阶段序号分别嵌入
  16 维。训练使用真实前缀，首位输入 START。只使用同一条记录里的实测构型与编码。
  六位从左到右对应阶段 1～6。001100 表示第 3、4 阶段使用腰部，000000 也是有效编码。
- GRU 前半程使用实测构型，后半程仅对训练数据的关节值加零均值高斯扰动并限幅。
  默认标准差为升降 2 mm、各旋转轴 1°。关闭扰动用 --lift-noise-mm 0 --angle-noise-deg 0。
  验证时不加扰动。训练时不会把真实编码强行分配给扩散模型随机生成的构型。

四、预测与导出

训练完成后，默认从 runs/xyz_joint_gru/checkpoints/ 读模型。

    python predict.py --backend pt --xyz 0.752692408 -0.036157519 0.829565727
    python export_onnx.py
    python predict.py --backend onnx --xyz 0.752692408 -0.036157519 0.829565727 --count 8 --top-k 3 --all

使用其他训练输出时，预测和导出都加 --checkpoints runs/exp02/checkpoints。
重新训练后要重新导出。ONNX 导出检查每个模型在批量 1、8、24 下的 PT 和 ONNX 数值。
PT 支持 CPU 和 CUDA，ONNX 使用 CPU。两者用相同的 NumPy 初始噪声生成方式。

- --count 是总构型数。按与逐关节中位数的归一化距离排序，首个构型作为默认结果。
  GRU 为每组构型独立计算 64 种编码的联合概率。--top-k 只影响每组保留的编码数量。
  --count 8 --top-k 3 --all 返回 8 组构型，每组附带 3 个编码。
- success 为 false 表示箱体最小 X 小于 0.5 m 或分类未通过，null 表示超出采样覆盖。
  true 表示生成了候选，未做碰撞检测、末端位姿或路径验证。
- probability 是可行性概率。joints 顺序为升降（米）、腰部、左臂 J1～J6、右臂 J1～J6
  （角度均用弧度）。升降范围 0～0.2 m，腰部 -11.46°～45°，两臂 J3 为 ±159.86°，
  其余臂关节为 ±180°。waist_code 和 waist_probability 为该构型的最高概率编码及其概率。
  waist_bit_probabilities 是各阶段使用腰部的边缘概率。
- --all 返回 candidates 对象列表，每项都含 joints 和自己的联动预测。--top-k 大于 1 时，
  每个返回构型另附 waist_candidates。inference_ms 不含加载模型和打印 JSON 的时间。

只部署 ONNX 时，安装 numpy、scipy、onnxruntime，复制 predict.py、arm_sampling.py 和
同一次导出的 classifier.onnx、diffusion.onnx、waist_gru.onnx 以及对应的 normalization.json、
coverage.npy。后五个文件放在同一个 --checkpoints 目录中。

    from predict import Predictor
    predictor = Predictor(backend="onnx", seed=42)
    result = predictor.predict([0.752692408, -0.036157519, 0.829565727], top_k=3, return_all=True)

五、评估

results/history.json 每行数值对按训练损失、验证损失排列。loss.png 只展示本次训练的模型。
metrics.json 中 best_epochs 记录各自最佳轮次，classification 按全部测试点统计。
waist_real_joints 输入实测构型，waist 输入扩散模型首选构型，均使用有解测试点，报告
完整编码 Top-1/3/5 命中率、逐位准确率及各阶段精确率、召回率和 F1。后者对照采集时
记录的编码，其他构型也可能有不同的有效方案。命中率不代表实际规划成功率。
lift_mae_mm、joint_mae_deg 比较生成构型与实测构型。confusion_matrix.png 展示可行性
混淆矩阵，waist_accuracy.png 展示生成构型对应的联动编码命中率。
