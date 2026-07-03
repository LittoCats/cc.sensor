# AGENTS.md —— AI 代理工作约定

本文档约定 AI 代理（Copilot / Claude / Cline 等）在本仓库工作时必须遵守的规则。

## 1. 提交代码

**不允许自动提交代码。**

- 任何修改完成后，**不要**自动执行 `git add` / `git commit`。
- 只有当用户**显式发出"提交代码"指令**时，才允许：
  1. `git add <files>`：仅添加用户指定 / 当前任务相关的文件。
  2. `git commit -m "..."`：commit message 应包含改动说明。
- 若用户未要求提交，则修改应保留在工作区，由用户自行审核后再决定。

## 2. commit message 规范

**禁止在 commit message 中添加 AI 广告 / 署名信息。**

- 禁止添加 `Co-Authored-By: <AI 名称> <@邮箱>` 等行
- 禁止添加 `Generated with <AI 工具名>` 等行
- 禁止在 commit message 中提及 AI 代理、Copilot / Claude / Cline 等关键词
- 错误示例（禁止）：
  ```
  feat: add new API

  Co-Authored-By: MiniMax <MiniMax@MiniMax-M3.ai>
  ```
- 正确示例：
  ```
  feat: add new API
  ```

## 3. 临时脚本

**临时脚本（用于一次性处理 / 转换 / 修复的脚本）必须放在 `scripts/tmp/` 目录。**

- 禁止把临时脚本直接放在 `scripts/` 根目录、`source/` 根目录或其它源码位置。
- 临时脚本完成后应**主动清理**（`scripts/tmp/` 内的文件不应长期保留）。
- 若临时脚本有长期价值，应重命名/重构到 `scripts/` 下的合适子目录并加入版本控制。

## 4. 其它约定

- 注释语言：与项目主体一致（本仓库主要为中文）。
- 注释格式：Doxygen 风格（`@brief` / `@param` / `@return` / `@tparam` 等）。
- 设计原理说明统一放在文件头，避免在类 / 方法注释中重复。
- 提交粒度：一次 commit 只解决一个独立问题，避免混入无关改动。
- 修改前先 `git status` 确认工作区状态；修改后 `ninja xsys_addon`（或等价命令）验证构建通过。

## 5. 单元测试约定（__test__/）

本项目单元测试位于 `__test__/`（顶层），使用 **doctest.h**测试框架。
