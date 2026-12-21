<img width="400" src="https://placo.readthedocs.io/en/latest/_static/placo.png" />

## Planning & Control

PlaCo is Rhoban's planning and control library. It is built on the top of [pinocchio](https://github.com/stack-of-tasks/pinocchio), [eiquadprog](https://github.com/stack-of-tasks/eiquadprog) QP solver, and fully written in C++ with Python bindings, allowing fast prototyping with good runtime performances. It features task-space inverse kinematics and dynamics (see below) high-level API for whole-body control tasks.

### Task-Space Inverse Kinematics

[![Quadruoped demo](https://github.com/Rhoban/placo-examples/blob/master/kinematics/videos/quadruped_targets.gif?raw=true)](https://github.com/Rhoban/placo-examples/blob/master/kinematics/videos/quadruped_targets.mp4?raw=true)

High-level API to specify tasks for constrained inverse kinematics (IK).

- [See documentation](https://placo.readthedocs.io/en/latest/kinematics/getting_started.html)
- [Examples](https://placo.readthedocs.io/en/latest/kinematics/examples_gallery.html)

### Task-Space Inverse Dynamics

[![Megabot demo](https://github.com/Rhoban/placo-examples/blob/master/dynamics/videos/megabot.gif?raw=true)](https://github.com/Rhoban/placo-examples/blob/master/dynamics/videos/megabot.mp4?raw=true)

High-level API to specify tasks for constrained inverse dynamics (ID).

- [See documentation](https://placo.readthedocs.io/en/latest/dynamics/getting_started.html)
- [Examples](https://placo.readthedocs.io/en/latest/dynamics/examples_gallery.html)


## Installing

PlaCo can be installed from ``pip``

```
pip install placo
```

Or [built from sources](https://placo.readthedocs.io/en/latest/basics/installation_source.html)

---

## 从源码编译

### 依赖

- CMake ≥ 3.10
- C++17 编译器 (GCC 11+)
- Eigen3
- [pinocchio](https://github.com/stack-of-tasks/pinocchio)
- [eigenpy](https://github.com/stack-of-tasks/eigenpy)
- [eiquadprog](https://github.com/stack-of-tasks/eiquadprog)
- jsoncpp
- Boost (filesystem, serialization, system, python)
- Python 3.10 + NumPy

推荐使用 conda 环境安装依赖：

```bash
conda create -n placo_env python=3.10
conda activate placo_env
conda install -c conda-forge pinocchio eigenpy eiquadprog jsoncpp boost numpy

————————————————————————————————————————————————————————————————————————————
# 安装运行时兼容库（解决 NumPy 2.x 与 eigenpy 3.7.0 的符号缺失问题）
cat > /tmp/numpy2_compat.c << 'EOF'
int EIGENPY_ARRAY_APIPyArray_RUNTIME_VERSION = 0;
EOF
gcc -shared -fPIC -o ~/.local/lib/libnumpy2_compat.so /tmp/numpy2_compat.c

# 将此行加入 ~/.bashrc 持久化
export LD_PRELOAD=$HOME/.local/lib/libnumpy2_compat.so
————————————————————————————————————————————————————————————————————————————
```

### 编译步骤

```bash
cd /home/jh/Placo

# 清理旧构建
rm -rf build
mkdir build && cd build

# CMake 配置（使用 conda 环境路径）
cmake .. \
  -DCMAKE_PREFIX_PATH=$CONDA_PREFIX \
  -DCMAKE_BUILD_TYPE=Release

——————————————————————————————————————
# 运行 cmake
  cmake .. \
    -DCMAKE_PREFIX_PATH=/home/jh/miniconda3/envs/placo_env \
    -DCMAKE_BUILD_TYPE=Release
——————————————————————————————————————

# 编译
make -j$(nproc)
```

### 产物

| 文件 | 路径 |
|------|------|
| Python 模块 | `build/lib/python3.10/site-packages/placo.so` |
| C++ 动态库 | `build/liblibplaco.so` |
| Python 工具 | `build/lib/python3.10/site-packages/placo_utils/` |

### 常见问题

#### 1. NumPy 2.x 符号缺失导致链接失败

**现象**：
```
undefined reference to `EIGENPY_ARRAY_API'
relocation R_X86_64_PC32 against undefined hidden symbol `EIGENPY_ARRAY_API'
```

**原因**：NumPy 2.x 将 C API 符号默认设为 `hidden` visibility，但 eigenpy 以 `default` visibility 导出。两者不匹配，链接器无法处理 PC-relative 重定位。

**修复**（已应用于 CMakeLists.txt）：为 `placo` 目标添加编译宏：
```cmake
target_compile_definitions(placo PRIVATE
    "NPY_API_SYMBOL_ATTRIBUTE=__attribute__((visibility(\"default\")))"
    "NPY_EXP_DTYPE_API_SYMBOL_ATTRIBUTE=__attribute__((visibility(\"default\")))")
```

#### 2. NumPy 2.x 新增符号 `EIGENPY_ARRAY_APIPyArray_RUNTIME_VERSION` 缺失

**现象**：
```
ImportError: undefined symbol: EIGENPY_ARRAY_APIPyArray_RUNTIME_VERSION
```

**原因**：NumPy 2.x 新增了 `PyArray_RUNTIME_VERSION` 符号，通过 `PY_ARRAY_UNIQUE_SYMBOL` 宏拼接为 `EIGENPY_ARRAY_APIPyArray_RUNTIME_VERSION`。但 eigenpy 基于 NumPy 1.x 编译，不导出此符号。

**修复**（已应用于 bindings/module.cpp）：在模块中提供该符号的定义：
```cpp
extern "C" {
__attribute__((visibility("default"))) int EIGENPY_ARRAY_APIPyArray_RUNTIME_VERSION = 0;
}
```

同时创建运行时兼容库供其他依赖使用：
```bash
cat > /tmp/numpy2_compat.c << 'EOF'
int EIGENPY_ARRAY_APIPyArray_RUNTIME_VERSION = 0;
EOF
gcc -shared -fPIC -o ~/.local/lib/libnumpy2_compat.so /tmp/numpy2_compat.c
export LD_PRELOAD=$HOME/.local/lib/libnumpy2_compat.so
```

#### 3. `Eigen::all` 被 Boost.Fusion 遮蔽

**现象**：
```
error: 'all' is not a member of 'Eigen'
note: 'boost::fusion::all' ...
```

**原因**：`pinocchio` 的头文件间接包含了 `boost/fusion/algorithm/query/all.hpp`，其中定义了 `boost::fusion::all` 函数，与 `Eigen::all` 产生命名冲突。

**修复**（已应用于 wheel_task.cpp）：将 `Eigen::all` 替换为 `Eigen::placeholders::all`：
```cpp
// 错误
A({ 0, 2 }, Eigen::all);
// 正确
A({ 0, 2 }, Eigen::placeholders::all);
```

#### 4. `cmake` 后报 `Current working directory cannot be established`

**原因**：曾 `rm -rf build` 时 shell 正好在 `build` 目录内，当前工作目录已被删除。

**修复**：
```bash
cd /home/jh/Placo    # 回到有效目录
mkdir build && cd build
cmake ..
```

#### 5. doxystub 后处理步骤失败

**现象**：
```
ImportError: pinocchio_pywrap_default...so: undefined symbol: ...
```

**原因**：`doxystub` 生成 `.pyi` 类型存根时需要 import placo，而 placo 又 import pinocchio。若 pinocchio 同样存在 NumPy 1.x/2.x 兼容问题，会导致段错误。

**处理**：编译本身可正常完成（`libplaco.so` 和 `placo.so` 已生成），仅 `.pyi` 文件需手动生成：
```bash
cd build/lib/python3.10/site-packages
LD_PRELOAD=$HOME/.local/lib/libnumpy2_compat.so \
  doxystub --module placo --doxygen_directory ../.. --output placo.pyi
```

## Resources

* [Documentation](https://placo.readthedocs.io/en/latest/)
* [Examples](https://github.com/rhoban/placo-examples) repository

## Citation

If you use PlaCo in your research, please cite the following paper:

```
@misc{duclusaud2025placo,
      title={PlaCo: a QP-based robot planning and control framework}, 
      author={Marc Duclusaud and Grégoire Passault and Vincent Padois and Olivier Ly},
      year={2025},
      eprint={2511.06141},
      archivePrefix={arXiv},
      primaryClass={cs.RO},
      url={https://arxiv.org/abs/2511.06141}, 
}
```
