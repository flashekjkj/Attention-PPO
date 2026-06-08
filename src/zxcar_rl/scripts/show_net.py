import matplotlib.pyplot as plt
import numpy as np

# ---------------------- 1. 录入你的实验数据 ----------------------
paths = np.arange(1, 11)  # 路径编号 1-10
# 原算法数据
original_steps = [43.80, 96.00, 129.20, 101.80, 34.00, 117.60, 87.40, 55.80, 94.40, 99.33]
original_length = [4.92, 14.34, 17.31, 13.96, 3.85, 15.09, 12.40, 7.08, 11.28, 12.45]
# 改进后算法数据
improved_steps = [43.00, 95.00, 129.00, 91.70, 35.70, 112.70, 70.30, 45.30, 84.30, 85.00]
improved_length = [4.87, 13.70, 16.80, 13.73, 3.74, 15.09, 12.08, 6.82, 11.21, 12.18]

# ---------------------- 2. 绘图配置 ----------------------
plt.rcParams['font.sans-serif'] = ['SimHei']  # 中文显示
plt.rcParams['axes.unicode_minus'] = False    # 负号显示
fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(16, 6))  # 1行2列子图
width = 0.35  # 柱子宽度

# ---------------------- 左图：平均步数对比 ----------------------
x = np.arange(len(paths))
ax1.bar(x - width/2, original_steps, width, label='原PPO算法', color='#4472C4')
ax1.bar(x + width/2, improved_steps, width, label='改进后算法', color='#FF8500')
# 标注数值
for i, v in enumerate(original_steps):
    ax1.text(i - width/2, v + 1, f'{v}', ha='center', fontsize=9)
for i, v in enumerate(improved_steps):
    ax1.text(i + width/2, v + 1, f'{v}', ha='center', fontsize=9)
# 图表设置
ax1.set_xlabel('路径编号', fontsize=12)
ax1.set_ylabel('平均步数', fontsize=12)
ax1.set_title('不同路径平均步数对比', fontsize=14, fontweight='bold')
ax1.set_xticks(x)
ax1.set_xticklabels(paths)
ax1.legend()
ax1.grid(axis='y', linestyle='--', alpha=0.3)

# ---------------------- 右图：平均路径长度对比 ----------------------
ax2.bar(x - width/2, original_length, width, label='原PPO算法', color='#4472C4')
ax2.bar(x + width/2, improved_length, width, label='改进后算法', color='#FF8500')
# 标注数值
for i, v in enumerate(original_length):
    ax2.text(i - width/2, v + 0.2, f'{v}', ha='center', fontsize=9)
for i, v in enumerate(improved_length):
    ax2.text(i + width/2, v + 0.2, f'{v}', ha='center', fontsize=9)
# 图表设置
ax2.set_xlabel('路径编号', fontsize=12)
ax2.set_ylabel('平均路径长度 (m)', fontsize=12)
ax2.set_title('不同路径平均路径长度对比', fontsize=14, fontweight='bold')
ax2.set_xticks(x)
ax2.set_xticklabels(paths)
ax2.legend()
ax2.grid(axis='y', linestyle='--', alpha=0.3)

# ---------------------- 整体布局 ----------------------
plt.suptitle('改进算法与原算法性能对比实验', fontsize=16, fontweight='bold')
plt.tight_layout()
# 保存高清图片（适配PPT）
plt.savefig('algorithm_comparison.png', dpi=300, bbox_inches='tight')
plt.show()