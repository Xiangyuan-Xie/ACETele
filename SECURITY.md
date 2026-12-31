# 安全反馈与使用边界

如发现可能导致意外运动、失去停止能力、越权控制或敏感信息泄露的问题，请先停止使用受影响的部署。通过[维护者邮箱](mailto:dragonboat_xxy@163.com)私下报告，避免将可操作细节、私钥、图像和现场身份信息发到公开议题。

请提供 ACETele 版本或提交号、设备与固件版本、使用的传输方式、预期行为、观察到的结果以及已脱敏的离线复现步骤。不要为了报告问题而在真机上重复危险动作。

## 部署边界

- 只安装可信 Python 插件。`check` 会加载选中的插件代码。设备子进程共享当前用户权限。
- 浏览器服务绑定本机回环地址，检查 Host、Origin 和本次会话令牌。仅在专用操作主机使用，不通过公开反向代理转发。有关浏览器连接的背景见 [OWASP WebSocket Security Cheat Sheet](https://cheatsheetseries.owasp.org/cheatsheets/WebSocket_Security_Cheat_Sheet.html)。
- ZeroMQ 默认使用本机链路。跨机器时使用隔离网络和预先核对的 CURVE 公钥。妥善保管 `.key_secret`，发生泄露后在两端替换对应身份。
- ROS 2 与厂商 DDS 使用现场网络和中间件的访问控制。D1-T 本地 IPC 使用仅当前用户可访问的目录和明确路径。
- 任何软件保持、超时和 STOP 均不能替代现场急停。使用前请阅读[硬件检查](docs/deployment.md#硬件检查)。
