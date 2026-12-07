import numpy as np
import onnxruntime as ort
import gc

# CUDA/cuDNN come from pip (onnxruntime-gpu[cuda,cudnn]), not the system: load them before any session
ort.preload_dlls()

def preprocess_grayscale(image):
    """Preprocess already grayscale image for ONNX model input"""
    if image is None:
        raise FileNotFoundError("Image not found")
    
    # Handle different input formats
    if len(image.shape) == 3:
        if image.shape[2] == 3:
            import cv2
            image = cv2.cvtColor(image, cv2.COLOR_RGB2GRAY)
        elif image.shape[2] == 1:
            image = image.squeeze(2)
        else:
            raise ValueError(f"Unsupported number of channels: {image.shape[2]}")
    elif len(image.shape) != 2:
        raise ValueError(f"Input must be 2D or 3D array, got shape: {image.shape}")
    
    # Ensure float32 in [0,1]
    image = image.astype(np.float32)
    if image.max() > 1.0:
        image = image / 255.0
    
    h, w = image.shape
    
    # Add size check to prevent memory issues
    max_dimension = 1920  # Maximum dimension
    if h > max_dimension or w > max_dimension:
        scale = max_dimension / max(h, w)
        new_h, new_w = int(h * scale), int(w * scale)
        import cv2
        image = cv2.resize(image, (new_w, new_h), interpolation=cv2.INTER_LINEAR)
        h, w = new_h, new_w
        print(f"Resized image to {w}x{h} to prevent memory issues")
    
    tensor = image.reshape(1, 1, h, w)
    return tensor, (h, w), image

class FeatureExtractor:
    """GPU-enabled feature extraction class with memory management"""
    def __init__(self, onnx_model_path, use_gpu=True):
        """Initialize the feature extractor with ONNX model"""
        print(f"Initializing FeatureExtractor with model: {onnx_model_path}")
        
        # Check available providers
        available_providers = ort.get_available_providers()
        print(f"Available ONNX providers: {available_providers}")
        
        try:
            # Configure providers with memory optimization
            if use_gpu and 'CUDAExecutionProvider' in available_providers:
                print("Configuring GPU execution with memory optimization...")
                
                # GPU configuration with memory limits and optimization
                cuda_provider_options = {
                    'device_id': 0,
                    'arena_extend_strategy': 'kNextPowerOfTwo',  # More aggressive extension
                    'gpu_mem_limit': 3 * 1024 * 1024 * 1024,    # Use 3GB of your 3.8GB available
                    'cudnn_conv_algo_search': 'EXHAUSTIVE',       # Better optimization
                    'do_copy_in_default_stream': True,
                    'enable_cuda_graph': False,                   # Disable for memory efficiency
                }
                                
                providers = [
                    ('CUDAExecutionProvider', cuda_provider_options),
                    'CPUExecutionProvider'  # Fallback
                ]
                
                # Session options with memory optimization
                sess_options = ort.SessionOptions()
                sess_options.enable_mem_pattern = True           # Disable memory pattern optimization
                sess_options.enable_cpu_mem_arena = True         # Disable CPU memory arena
                sess_options.enable_mem_reuse = True             # Disable memory reuse
                sess_options.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
                
            else:
                print("Using CPU execution")
                providers = ['CPUExecutionProvider']
                sess_options = ort.SessionOptions()
                sess_options.intra_op_num_threads = 2
                sess_options.inter_op_num_threads = 2
                sess_options.enable_cpu_mem_arena = False
            
            # Create session with memory-optimized configuration
            self.session = ort.InferenceSession(
                onnx_model_path,
                sess_options=sess_options,
                providers=providers
            )
            
            # Check what provider is actually being used
            actual_providers = self.session.get_providers()
            print(f"Session created with providers: {actual_providers}")
            
            self.using_gpu = 'CUDAExecutionProvider' in actual_providers
            device_str = "GPU" if self.using_gpu else "CPU"
            print(f"✓ {device_str} acceleration ACTIVE")
            
            # Store input/output info for efficiency
            self.input_name = self.session.get_inputs()[0].name
            self.output_names = [o.name for o in self.session.get_outputs()]
            
            print(f"Model ready - Input: {self.input_name}, Outputs: {self.output_names}")
                
        except Exception as e:
            print(f"Failed to create ONNX session: {e}")
            raise

    def clear_memory(self):
        """Clear GPU memory and force garbage collection"""
        try:
            # Force garbage collection
            gc.collect()
            
            # Clear CUDA cache if available
            try:
                import torch
                if torch.cuda.is_available():
                    torch.cuda.empty_cache()
                    torch.cuda.synchronize()
                    torch.cuda.ipc_collect()  # Additional cleanup
            except ImportError:
                pass
            
            # ONNX Runtime memory cleanup
            try:
                if hasattr(self.session, 'end_profiling'):
                    self.session.end_profiling()
            except:
                pass
                
        except Exception as e:
            print(f"Warning: Could not clear memory: {e}")


    def reset_session_if_needed(self):
        """Reset ONNX session to clear arena fragmentation"""
        if hasattr(self, '_inference_count'):
            self._inference_count += 1
            if self._inference_count % 10 == 0:  # Reset every 10 inferences
                print("Resetting ONNX session to clear memory fragmentation...")
                old_session = self.session
                
                # Recreate with same config
                self.session = ort.InferenceSession(
                    self.onnx_model_path,
                    sess_options=self.sess_options,
                    providers=self.providers
                )
                
                del old_session
                gc.collect()
        else:
            self._inference_count = 1

    def get_gpu_memory_info(self):
        """Get GPU memory information"""
        try:
            import torch
            if torch.cuda.is_available():
                total = torch.cuda.get_device_properties(0).total_memory
                reserved = torch.cuda.memory_reserved(0)
                allocated = torch.cuda.memory_allocated(0)
                free = total - allocated
                
                return {
                    'total_mb': total / 1024 / 1024,
                    'free_mb': free / 1024 / 1024,
                    'allocated_mb': allocated / 1024 / 1024,
                    'reserved_mb': reserved / 1024 / 1024
                }
        except:
            pass
        return None

    def extract_and_match_features(self, img0, img1, visualize=False):
        """Extract features and find matches between two grayscale images"""
        # Add memory check at the start
        self.reset_session_if_needed()
        mem_info = self.get_gpu_memory_info()
        if mem_info and mem_info['free_mb'] < 500:  # Less than 500MB free
            print(f"Warning: Low GPU memory: {mem_info['free_mb']:.0f}MB free")
            self.clear_memory()
        
        # Validate inputs
        if not isinstance(img0, np.ndarray) or not isinstance(img1, np.ndarray):
            raise TypeError("Images must be numpy arrays")
        
        if len(img0.shape) not in [2, 3] or len(img1.shape) not in [2, 3]:
            raise ValueError(f"Images must be 2D or 3D arrays, got shapes: {img0.shape}, {img1.shape}")
        
        try:
            # Store original dimensions for keypoint scaling
            original_h0, original_w0 = img0.shape[:2]
            original_h1, original_w1 = img1.shape[:2]
            
            # Resize images to max 640px height while preserving aspect ratio
            import cv2
            
            def resize_to_max_height(image, max_height=640):
                h, w = image.shape[:2]
                if h <= max_height:
                    return image, 1.0  # No scaling needed
                
                # Calculate scale factor to fit height
                scale = max_height / h
                new_w = int(w * scale)
                new_h = max_height
                
                resized = cv2.resize(image, (new_w, new_h), interpolation=cv2.INTER_LINEAR)
                return resized, scale
            
            processed_img0, scale0 = resize_to_max_height(img0)
            processed_img1, scale1 = resize_to_max_height(img1)
            
            print(f"Image scaling - img0: {img0.shape} -> {processed_img0.shape} (scale: {scale0:.3f})")
            print(f"Image scaling - img1: {img1.shape} -> {processed_img1.shape} (scale: {scale1:.3f})")
            
            # Preprocess the resized images
            tensor0, shape0, _ = preprocess_grayscale(processed_img0.copy())
            tensor1, shape1, _ = preprocess_grayscale(processed_img1.copy())
            
            # Calculate total scaling factors (initial resize + any additional preprocessing resize)
            total_scale_x0 = original_w0 / shape0[1]
            total_scale_y0 = original_h0 / shape0[0]
            total_scale_x1 = original_w1 / shape1[1]
            total_scale_y1 = original_h1 / shape1[0]
            
            # Check tensor sizes
            tensor_size_mb = (tensor0.nbytes + tensor1.nbytes) / (1024 * 1024)
            print(f"Tensor memory usage: {tensor_size_mb:.1f}MB")
            if tensor_size_mb > 100:  # Warn if > 100MB
                print(f"Warning: Large tensor size: {tensor_size_mb:.1f}MB")
            
            # Concatenate for batch processing
            input_tensor = np.concatenate([tensor0, tensor1], axis=0)
            input_tensor = np.ascontiguousarray(input_tensor, dtype=np.float32)
            
            device_str = "GPU" if self.using_gpu else "CPU"
            
            import time
            start_time = time.time()
            
            # Run inference with error handling
            try:
                outputs = self.session.run(None, {self.input_name: input_tensor})
            except ort.capi.onnxruntime_pybind11_state.RuntimeException as e:
                if "Failed to allocate memory" in str(e):
                    print(f"GPU memory allocation failed. Clearing memory and retrying...")
                    self.clear_memory()
                    
                    # Try again with memory cleared
                    print("Retrying with memory cleared...")
                    outputs = self.session.run(None, {self.input_name: input_tensor})
                else:
                    raise e
            
            inference_time = time.time() - start_time
            print(f"{device_str} inference completed in {inference_time:.3f}s")
            
            # Process outputs
            outputs_dict = dict(zip(self.output_names, outputs))
            
            # Extract results - handle different output formats
            if "keypoints" in outputs_dict:
                # Format 1: keypoints array with batch dimension
                keypoints = outputs_dict["keypoints"]
                if len(keypoints.shape) == 3 and keypoints.shape[0] == 2:
                    kpts0 = keypoints[0]  # from first image
                    kpts1 = keypoints[1]  # from second image
                else:
                    kpts0 = keypoints
                    kpts1 = keypoints
            else:
                # Format 2: separate keypoint arrays
                kpts0 = outputs_dict.get("keypoints0", np.array([]))
                kpts1 = outputs_dict.get("keypoints1", np.array([]))
            
            matches = outputs_dict.get("matches", np.array([]))
            scores = outputs_dict.get("mscores", outputs_dict.get("scores", np.array([])))
            
            # Scale keypoints back to original image dimensions
            if len(kpts0) > 0:
                kpts0_scaled = kpts0.copy().astype(np.float32)  # Convert to float first
                kpts0_scaled[:, 0] *= total_scale_x0  # Scale x coordinates
                kpts0_scaled[:, 1] *= total_scale_y0  # Scale y coordinates
                
                # Ensure keypoints are within original image bounds
                kpts0_scaled[:, 0] = np.clip(kpts0_scaled[:, 0], 0, original_w0 - 1)
                kpts0_scaled[:, 1] = np.clip(kpts0_scaled[:, 1], 0, original_h0 - 1)
                kpts0 = kpts0_scaled

            if len(kpts1) > 0:
                kpts1_scaled = kpts1.copy().astype(np.float32)  # Convert to float first
                kpts1_scaled[:, 0] *= total_scale_x1  # Scale x coordinates
                kpts1_scaled[:, 1] *= total_scale_y1  # Scale y coordinates
                
                # Ensure keypoints are within original image bounds
                kpts1_scaled[:, 0] = np.clip(kpts1_scaled[:, 0], 0, original_w1 - 1)
                kpts1_scaled[:, 1] = np.clip(kpts1_scaled[:, 1], 0, original_h1 - 1)
                kpts1 = kpts1_scaled
                        
            print(f"Results: {len(kpts0)} kpts0, {len(kpts1)} kpts1, {len(matches)} matches")
            print(f"Keypoints scaled back to original dimensions: ({original_w0}x{original_h0}), ({original_w1}x{original_h1})")
            
            # Clear memory after processing
            self.clear_memory()
            
            # Return in the format expected by C++: (kpts0, matches, kpts1)
            return kpts0, matches, kpts1
            
        except Exception as e:
            print(f"Error in extract_and_match_features: {e}")
            import traceback
            traceback.print_exc()
            
            # Clear memory on error
            self.clear_memory()
            raise

    def __del__(self):
        """Cleanup when object is destroyed"""
        try:
            self.clear_memory()
        except:
            pass