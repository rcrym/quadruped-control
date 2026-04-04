

# X Y Z


    # obs = torch.tensor([
    #     base_lin_vel[0], base_lin_vel[1], base_lin_vel[2],       # 3
    #     base_ang_vel[0], base_ang_vel[1], base_ang_vel[2],       # 3
    #     projected_gravity[0], projected_gravity[1], projected_gravity[2],  # 3
    #     vel_cmd[0], vel_cmd[1], vel_cmd[2],                      # 3
    #     *joint_pos_rel,                                           # 12
    #     *joint_vel_rel,                                           # 12
    #     *last_action,                                             # 12
    # ], dtype=torch.float32).unsqueeze(0)  # shape (1, 48)
    