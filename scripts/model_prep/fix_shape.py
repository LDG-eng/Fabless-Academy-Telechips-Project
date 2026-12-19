import onnx
from onnx import shape_inference

model = onnx.load("model.onnx")

def get_dims(t):
    return [d.dim_value if d.dim_value > 0 else d.dim_param for d in t.type.tensor_type.shape.dim]

print("=== 변경 전 ===")
for i in model.graph.input:
    print("Input :", i.name, get_dims(i))
for o in model.graph.output:
    print("Output:", o.name, get_dims(o))

# 입력 텐서(NCHW/NHWC 자동 판별) 정적 Shape 고정
inp0 = model.graph.input[0]
inp_dims = inp0.type.tensor_type.shape.dim
target_shape = [1, 224, 224, 3] if (len(inp_dims) == 4 and inp_dims[3].dim_value == 3) else [1, 3, 224, 224]

for d, val in zip(inp_dims, target_shape):
    d.ClearField("dim_param")
    d.dim_value = val

# 출력 및 중간 텐서의 동적 배치 축도 1로 치환
for t in list(model.graph.output) + list(model.graph.value_info):
    dims = t.type.tensor_type.shape.dim
    if len(dims) > 0 and dims[0].dim_param:
        dims[0].ClearField("dim_param")
        dims[0].dim_value = 1

model = shape_inference.infer_shapes(model)
onnx.checker.check_model(model)
onnx.save(model, "eye_mobilev2_static.onnx")

print("\n=== 변경 후 ===")
for i in model.graph.input:
    print("Input :", i.name, get_dims(i))
for o in model.graph.output:
    print("Output:", o.name, get_dims(o))
print("Saved: eye_mobilev2_static.onnx")
