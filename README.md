# Swiftlet Bird Counting with NVIDIA Isaac ROS                                  
                                                                                
A real-time computer vision pipeline for counting swiftlet birds entering and   
exiting nests using NVIDIA Jetson platforms and Isaac ROS framework.            
                                                                                
## Why This Repository                                                          
                                                                                
This project provides an automated solution for monitoring swiftlet bird        
activity in birdhouses, which is crucial for:                                   
- Swiftlet farming management                                                   
- Nest harvesting optimization                                                  
- Bird population tracking                                                      
                                                                                
## Background                                                                   
                                                                                
Swiftlet birds (Collocalia species) are economically valuable for their edible  
nests. Traditional manual counting is labor-intensive and error-prone. This     
system uses:                                                                    
- NVIDIA Jetson's GPU acceleration                                              
- Background subtraction (MOG2 algorithm)                                       
- Object tracking with Hungarian algorithm                                      
- Directional counting based on movement patterns                               
                                                                                
## Use Cases                                                                    
                                                                                
1. **Commercial Birdhouse Monitoring**: Track daily bird activity patterns      
2. **Research Applications**: Study swiftlet behavior and nesting patterns      
3. **Harvest Planning**: Determine optimal times for nest collection            
                                                                                
## Quick Start                                                                  
                                                                                
1. Set up environment variables:                                                
```bash                                                                         
echo "export LD_PRELOAD=/usr/lib/aarch64-linux-gnu/libgomp.so.1" >> ~/.bashrc   
source ~/.bashrc                                                                
```                                                                             
                                                                                
2. Install NVIDIA-side dependencies:                                            
```bash                                                                         
cd nvidia_side                                                                  
pip3 install -r requirements.txt                                                
```                                                                             
                                                                                
3. Start camera stream:                                                         
```bash                                                                         
gst-launch-1.0 nvarguscamerasrc ! 'video/x-raw(memory:NVMM), format=NV12,       
width=640, height=480, framerate=60/1' ! nvv4l2h264enc insert-sps-pps=true !    
h264parse config-interval=-1 ! rtph264pay pt=96 ! udpsink host=localhost        
port=51234 &                                                                    
```                                                                             
                                                                                
## Detailed Installation and Usage                                              
                                                                                
### Prerequisites                                                               
- NVIDIA Jetson platform (tested on Jetson Nano/Xavier)                         
- JetPack SDK with CUDA support                                                 
- OpenCV with CUDA acceleration                                                 
- Isaac ROS framework                                                           
                                                                                
### Pipeline Components                                                         
                                                                                
1. **EventMaker**: Background subtraction and motion detection                  
   - MOG2 background model with configurable history and variance threshold     
   - Generates binary masks of moving objects                                   
                                                                                
2. **ImageStorer**: Video recording and storage management                      
   - Automatically manages storage space                                        
   - Configurable maximum directory size                                        
   - Creates new recordings on significant motion events                        
                                                                                
3. **Tracker**: Object tracking and counting                                    
   - Hungarian algorithm for object association                                 
   - Directional counting based on movement vectors                             
   - Configurable angle thresholds for in/out classification                    
                                                                                
### Configuration Parameters                                                    
                                                                                
Key parameters in `Tracker.hpp`:                                                
- `max_centroid_distance_ratio`: Maximum distance between frames to consider    
same object                                                                     
- `in_out_angle_in/out`: Angle thresholds for counting birds entering/exiting   
- `max_encounter_value`: Maximum frames an object can be tracked                
                                                                                
## Development Progress                                                         
                                                                                
✅ Core computer vision pipeline                                                
✅ Real-time object tracking                                                    
✅ Directional counting algorithm                                               
✅ Storage management system                                                    
                                                                                
## What This Repository Doesn't Yet Solve                                       
                                                                                
- Multi-camera synchronization                                                  
- Long-term bird identification (only short-term tracking)                      
- Automatic nest detection                                                      
- Web-based monitoring interface (basic SQLite logging exists)                  
                                                                                
## Contributing                                                                 
                                                                                
Contributions are welcome! Please:                                              
1. Fork the repository                                                          
2. Create a feature branch                                                      
3. Submit a pull request with clear documentation                               
                                                                                
## License                                                                      
                                                                                
This project is licensed under the [Apache License 2.0](LICENSE).               
