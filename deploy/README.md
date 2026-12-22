# SO-101 数字孪生控制台的 1Panel 部署

服务器演示沿用 Windows 控制台的页面、STL 双臂模型和运动规划。访客共用一台虚拟从臂，可以预览和执行模拟动作。USB 双臂、相机、录制和 DeepSeek 配置通过 Windows 控制台使用。

1. 从公开仓库下载指定提交的源码压缩包并解压到服务器。通过 1Panel 从 `deploy/compose.yaml` 创建编排。使用网页的协议和主机设置 `SO101_ORIGIN`，有非标准端口时加上端口。
2. 确认容器启动。默认上游地址为 `127.0.0.1:18765`。
3. 在 OpenResty 添加 `/so101/` 代理。后端 URL 末尾的 `/` 让代理剥去路径前缀。

   ```nginx
   location /so101/ {
       proxy_pass http://127.0.0.1:18765/;
       proxy_set_header Host $http_host;
   }
   ```

4. 在浏览器打开 `/so101/`，确认顶部显示「云端仿真」且双臂 STL 网格加载完成。在「动作控制」输入「让夹爪张开一点」，生成预览、启用动作并执行，核对夹爪读数。

本机无硬件验证使用 `python -B -m unittest discover -s tests -v`。启动真机控制台见[项目复现指南](../README.md)。
