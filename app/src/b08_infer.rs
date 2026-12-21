// Included in tpu::imp in the isolated build. Explicit opt-in raw-head API:
// never auto-detect semantics by shape, as stock v4 and p2_04 have identical shapes.
impl YoloModel {
    pub fn infer_b08_raw(
        &mut self,
        frame: &CameraFrame,
        config: InferenceConfig,
        grid: Option<&mut [u8]>,
        timing: &mut super::InferTiming,
    ) -> Result<Vec<Detection>, TpuError> {
        let begin = std::time::Instant::now();
        use crate::b08::{prepare, Decode, Head};
        use crate::detector::Box2d;
        let (w, h) = self.input_dimensions();
        let src = (usize::from(frame.width), usize::from(frame.height));
        if self.input_num != 1
            || self.output_num != 1
            || self.input_format != ModelInputFormat::Yuv420Planar
            || config.classes_num != 1
            || !matches!((w, h), (512, 384) | (640, 480) | (768, 576))
        {
            return Err(TpuError::new("expected B08 I420 single-class model"));
        }
        let (ptr, len) = self.input_buffer()?;
        // input_buffer has already checked for null and insufficient storage.
        let tensor = unsafe { &*self.input };
        if tensor.fmt != CVI_FMT_UINT8 || tensor.mem_size != len {
            return Err(TpuError::new("expected tightly packed uint8 I420"));
        }
        let dst = unsafe { slice::from_raw_parts_mut(ptr, len) };
        prepare(&frame.pixels, src, dst, (w as usize, h as usize), grid).map_err(TpuError::new)?;
        timing.preprocess_us = begin.elapsed().as_micros() as i64;
        let start = std::time::Instant::now();
        let rc = unsafe { CVI_NN_Forward(self.model, self.inputs, 1, self.outputs, 1) };
        if rc != CVI_RC_SUCCESS {
            return Err(TpuError::new(format!("B08 forward failed {rc}")));
        }
        timing.forward_us = start.elapsed().as_micros() as i64;
        let post = std::time::Instant::now();
        let output = unsafe { &mut *self.outputs };
        let dims = self.output_shapes[0].dim;
        let count = output.count;
        let data = unsafe { CVI_NN_TensorPtr(output) }.cast::<f32>();
        if output.fmt != CVI_FMT_FP32
            || data.is_null()
            || !data.is_aligned()
            || count > output.mem_size.min(isize::MAX as usize) / 4
            || !crate::detector::valid_yolo_shape([dims[0], dims[1], dims[2], dims[3]], 1, count)
        {
            return Err(TpuError::new("expected B08 FP32 [1,5,N,1]"));
        }
        // Borrow the output only until the next Forward. C already inverts
        // letterboxing and performs NMS, so skip the stock postprocessing path.
        let values = unsafe { slice::from_raw_parts(data, count) };
        let decoder = Decode {
            head: Head::Raw,
            source: (src.0 as u32, src.1 as u32),
            input: (w as u32, h as u32),
            confidence: config.confidence_threshold,
            iou: config.iou_threshold,
            iomin: 0.0,
        };
        let (boxes, n) = decoder
            .run(values, dims[2] as usize)
            .map_err(TpuError::new)?;
        let found = boxes[..n]
            .iter()
            .map(|b| Detection {
                bbox: Box2d {
                    x: 0.5 * (b.x1 + b.x2),
                    y: 0.5 * (b.y1 + b.y2),
                    w: b.x2 - b.x1,
                    h: b.y2 - b.y1,
                },
                score: b.score,
                cls: 0,
                batch_idx: 0,
            })
            .filter(|d| crate::tracking::valid_box(d, src.0 as i32, src.1 as i32))
            .collect();
        timing.postprocess_us = post.elapsed().as_micros() as i64;
        Ok(found)
    }
}
