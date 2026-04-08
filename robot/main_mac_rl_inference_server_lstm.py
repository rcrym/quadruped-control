import argparse                                                                                                                                          
import socket
import numpy as np
import torch
LISTEN_IP   = "0.0.0.0"
LISTEN_PORT = 5005
OBS_DIM     = 45                                                                                                                                           
ACT_DIM     = 12
                                                                                                                                                           
                                                                                                                                                         
def load_policy(path: str) -> tuple:
    print(f"Loading policy: {path}")
    policy = torch.jit.load(path, map_location="cpu")
    policy.eval()                                                                                                                                          
    # Detect if recurrent by checking for reset_memory method
    is_recurrent = hasattr(policy, 'reset_memory')                                                                                                         
    print(f"Policy loaded. Recurrent: {is_recurrent}")                                                                                                   
    return policy, is_recurrent                                                                                                                            
                                                                                                                                                         
                                                                                                                                                           
def run_server(policy_path: str):                                                                                                                        
    policy, is_recurrent = load_policy(policy_path)
                                                                                                                                                           
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((LISTEN_IP, LISTEN_PORT))                                                                                                                    
    print(f"Listening on {LISTEN_IP}:{LISTEN_PORT}")                                                                                                     
                                                                                                                                                           
    # Reset hidden state at startup
    if is_recurrent:                                                                                                                                       
        policy.reset_memory()                                                                                                                            
        print("LSTM hidden state initialized.")
                                                                                                                                                           
    count = 0
    with torch.inference_mode():                                                                                                                           
        while True:                                                                                                                                      
            try:
                data, addr = sock.recvfrom(OBS_DIM * 4 + 1)  # +1 for reset flag
                                                                                                                                                           
                # Optional: Pi can send a leading reset byte                                                                                               
                reset_flag = data[0] if len(data) == OBS_DIM * 4 + 1 else 0                                                                                
                obs_bytes  = data[1:] if len(data) == OBS_DIM * 4 + 1 else data                                                                            
                                                                                                                                                           
                if len(obs_bytes) != OBS_DIM * 4:                                                                                                          
                    print(f"Bad packet: {len(obs_bytes)} bytes")                                                                                           
                    continue                                                                                                                             
                if reset_flag and is_recurrent:                                                                                                            
                    policy.reset_memory()
                    print("Hidden state reset.")                                                                                                           
                                                                                                                                                         
                obs_np     = np.frombuffer(obs_bytes, dtype=np.float32).copy()                                                                             
                obs_tensor = torch.from_numpy(obs_np).unsqueeze(0)  # (1, 45)
                act_tensor = policy(obs_tensor)                      # handles hidden state internally                                                     
                act_np     = act_tensor.squeeze(0).numpy().astype(np.float32)                                                                              
 
                sock.sendto(act_np.tobytes(), addr)                                                                                                        
                                                                                                                                                         
                count += 1
                if count % 100 == 0:
                    print(f"[{count}] min={act_np.min():+.3f} max={act_np.max():+.3f} "
                          f"mean_abs={np.abs(act_np).mean():.3f}")                                                                                         
                                                                                                                                                           
            except KeyboardInterrupt:                                                                                                                      
                print("\nShutting down.")                                                                                                                  
                break                                                                                                                                    
            except Exception as e:
                print(f"Error: {e}")
    sock.close()
if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--policy", required=True)                                                                                                         
    args = parser.parse_args()
    run_server(args.policy)     