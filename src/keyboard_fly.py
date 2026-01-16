import asyncio
import cv2
import numpy as np
from mavsdk import System
from mavsdk.offboard import (OffboardError, VelocityBodyYawspeed)

async def run():
    # ================= 1. 连接与初始化 (完全模仿 ai_pilot.py) =================
    drone = System()
    print("⏳ 连接 PX4 (UDP 14540)...")
    await drone.connect(system_address="udp://:14540")

    print("⏳ 等待连接确认...")
    async for state in drone.core.connection_state():
        if state.is_connected:
            print("✅ PX4 已连接")
            break

    # [环境补丁] ai_pilot.py 没写这个，但为了防止你的环境自动降落，必须加上
    print("🔧 配置参数 (防止无遥控器降落)...")
    try:
        await drone.param.set_param_int("COM_RC_IN_MODE", 1)
        await drone.param.set_param_int("NAV_RCL_ACT", 0)
        await drone.param.set_param_int("NAV_DLL_ACT", 0)
        await drone.param.set_param_int("COM_RCL_EXCEPT", 4)
    except: pass

    # ================= 2. 起飞流程 =================
    print("⏳ 等待 GPS 锁定...")
    async for health in drone.telemetry.health():
        if health.is_global_position_ok and health.is_home_position_ok:
            print("✅ GPS 锁定")
            break
            
    print("🔫 解锁 (Arming)...")
    try:
        await drone.action.arm()
    except: pass # 如果已经解锁，忽略错误

    print("🛫 起飞 (Takeoff)...")
    await drone.action.takeoff()
    print("⏳ 等待 8秒 爬升...")
    await asyncio.sleep(8)

    # ================= 3. 键盘控制循环 (模仿 goto_target 逻辑) =================
    print("\n🎮 控制系统启动！(点击小窗控制: W/S/A/D/U/J)")
    
    speed = 2.0
    
    while True:
        # --- A. 获取键盘输入 ---
        img = np.zeros((200, 400), dtype=np.uint8)
        cv2.putText(img, "Control: W/S/A/D U/J", (20, 100), cv2.FONT_HERSHEY_SIMPLEX, 0.8, 255, 2)
        cv2.imshow("PX4 Control", img)
        key = cv2.waitKey(50) & 0xFF 

        if key == 27: # Esc
            break
        
        # 设定当前想要的速度
        fwd, right, down, yaw = 0.0, 0.0, 0.0, 0.0
        
        if key == ord('w'): fwd = speed
        elif key == ord('s'): fwd = -speed
        elif key == ord('a'): right = -speed
        elif key == ord('d'): right = speed
        elif key == ord('u'): down = -speed # 上 (负数)
        elif key == ord('j'): down = speed  # 下 (正数)

        # --- B. 核心模仿逻辑 (The "ai_pilot" Logic) ---
        
        # 1. 无论能不能飞，先发指令！(Setpoint)
        # 就像 ai_pilot.py 里的 await drone.offboard.set_position_ned(target_pos)
        try:
            await drone.offboard.set_velocity_body(
                VelocityBodyYawspeed(fwd, right, down, yaw)
            )
        except Exception: 
            pass # 发送失败也不管，继续跑

        # 2. 尝试启动 Offboard，如果报错就【忽略】！
        # 就像 ai_pilot.py 里的 try: start() except: pass
        # 这保证了：如果还没启动，就试着启动；如果已经启动了，就继续飞。
        try:
            await drone.offboard.start()
        except OffboardError:
            # 这里不打印错误，假装什么都没发生，正如 ai_pilot.py 所做的那样
            pass 

        # 3. 稍微等待一下，维持发送频率 (ai_pilot 用的是 sleep(0.2))
        # 键盘控制需要更灵敏一点，我们用 0.05
        # await asyncio.sleep(0.05) 
        # 注意：cv2.waitKey(50) 已经包含 50ms 的等待了，所以这里不需要额外的 sleep

    # ================= 4. 退出 =================
    print("🛑 降落...")
    try:
        await drone.offboard.stop()
    except: pass
    await drone.action.land()
    cv2.destroyAllWindows()

if __name__ == "__main__":
    loop = asyncio.get_event_loop()
    loop.run_until_complete(run())