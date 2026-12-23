#include "Dx12LineRenderer.h"
#include <cstddef>
#include <cstring>
#include <stdexcept>
#include <string>
#include <d3dcompiler.h>
#include <glm/gtc/type_ptr.hpp>

#pragma comment(lib, "d3dcompiler.lib")

using Microsoft::WRL::ComPtr;

static const char kShaderSrc[] = R"(
cbuffer Constants : register(b0)
{
	float4x4 uProj;        // column-major, like glm
	float3   uColor;
	float    uPointSize;   // pixels
	float2   uViewport;    // pixels
};

float4 LineVS(float2 pos : POSITION) : SV_Position
{
	return mul(uProj, float4(pos, 0.0, 1.0));
}

// No point size in D3D12: each point is an instanced square of 4 vertices
float4 PointVS(float2 pos : POSITION, uint id : SV_VertexID) : SV_Position
{
	float2 corner = float2(id & 1, id >> 1) * 2.0 - 1.0;
	float4 clip = mul(uProj, float4(pos, 0.0, 1.0));
	clip.xy += corner * uPointSize / uViewport * clip.w;
	return clip;
}

float4 PS() : SV_Target
{
	return float4(uColor, 1.0);
}
)";

// Same layout as the cbuffer
struct Constants
{
	glm::mat4 proj;
	glm::vec3 color;
	float     pointSize;
	glm::vec2 viewport;
};
static_assert(sizeof(Constants) == 22 * sizeof(float));

static constexpr UINT kColorOffset    = offsetof(Constants, color) / 4;
static constexpr UINT kViewportOffset = offsetof(Constants, viewport) / 4;

static ComPtr<ID3DBlob> Compile(const char* entry, const char* target)
{
	UINT flags = D3DCOMPILE_ENABLE_STRICTNESS;
#ifdef _DEBUG
	flags |= D3DCOMPILE_DEBUG | D3DCOMPILE_SKIP_OPTIMIZATION;
#endif
	ComPtr<ID3DBlob> code, errors;
	HRESULT hr = D3DCompile(kShaderSrc, sizeof(kShaderSrc) - 1, "LineRenderer.hlsl", nullptr, nullptr, entry, target, flags, 0, &code, &errors);
	if (FAILED(hr) && errors)
		throw std::runtime_error(std::string("Shader ") + entry + ": " + static_cast<const char*>(errors->GetBufferPointer()));
	ThrowIfFailed(hr, "D3DCompile");
	return code;
}

void Dx12LineRenderer::Init()
{
	ID3D12Device* device = m_context.Device();

	D3D12_ROOT_PARAMETER param = {};
	param.ParameterType = D3D12_ROOT_PARAMETER_TYPE_32BIT_CONSTANTS;
	param.Constants.Num32BitValues = sizeof(Constants) / 4;
	param.ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;
	D3D12_ROOT_SIGNATURE_DESC rootDesc = {};
	rootDesc.NumParameters = 1;
	rootDesc.pParameters = &param;
	rootDesc.Flags = D3D12_ROOT_SIGNATURE_FLAG_ALLOW_INPUT_ASSEMBLER_INPUT_LAYOUT;
	ComPtr<ID3DBlob> blob;
	ThrowIfFailed(D3D12SerializeRootSignature(&rootDesc, D3D_ROOT_SIGNATURE_VERSION_1, &blob, nullptr), "D3D12SerializeRootSignature");
	ThrowIfFailed(device->CreateRootSignature(0, blob->GetBufferPointer(), blob->GetBufferSize(), IID_PPV_ARGS(&m_rootSignature)), "CreateRootSignature");

	ComPtr<ID3DBlob> lineVS = Compile("LineVS", "vs_5_0");
	ComPtr<ID3DBlob> pointVS = Compile("PointVS", "vs_5_0");
	ComPtr<ID3DBlob> ps = Compile("PS", "ps_5_0");

	D3D12_INPUT_ELEMENT_DESC input = { "POSITION", 0, DXGI_FORMAT_R32G32_FLOAT, 0, 0, D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA, 0 };
	D3D12_GRAPHICS_PIPELINE_STATE_DESC desc = {};
	desc.pRootSignature = m_rootSignature.Get();
	desc.VS = { lineVS->GetBufferPointer(), lineVS->GetBufferSize() };
	desc.PS = { ps->GetBufferPointer(), ps->GetBufferSize() };
	desc.BlendState.RenderTarget[0].RenderTargetWriteMask = D3D12_COLOR_WRITE_ENABLE_ALL;
	desc.SampleMask = UINT_MAX;
	desc.RasterizerState.FillMode = D3D12_FILL_MODE_SOLID;
	desc.RasterizerState.CullMode = D3D12_CULL_MODE_NONE;
	desc.InputLayout = { &input, 1 };
	desc.PrimitiveTopologyType = D3D12_PRIMITIVE_TOPOLOGY_TYPE_LINE;
	desc.NumRenderTargets = 1;
	desc.RTVFormats[0] = Dx12Context::kFormat;
	desc.SampleDesc.Count = 1;
	ThrowIfFailed(device->CreateGraphicsPipelineState(&desc, IID_PPV_ARGS(&m_linePipeline)), "Create line pipeline");

	input.InputSlotClass = D3D12_INPUT_CLASSIFICATION_PER_INSTANCE_DATA;
	input.InstanceDataStepRate = 1;
	desc.VS = { pointVS->GetBufferPointer(), pointVS->GetBufferSize() };
	desc.PrimitiveTopologyType = D3D12_PRIMITIVE_TOPOLOGY_TYPE_TRIANGLE;
	ThrowIfFailed(device->CreateGraphicsPipelineState(&desc, IID_PPV_ARGS(&m_pointPipeline)), "Create point pipeline");
}

void Dx12LineRenderer::BeginFrame(int framebufferW, int framebufferH)
{
	ID3D12GraphicsCommandList* list = m_context.CommandList();

	const float black[4] = { 0.0f, 0.0f, 0.0f, 1.0f };
	list->ClearRenderTargetView(m_context.CurrentRtv(), black, 0, nullptr);

	D3D12_VIEWPORT viewport = { 0.0f, 0.0f, (float)framebufferW, (float)framebufferH, 0.0f, 1.0f };
	D3D12_RECT scissor = { 0, 0, framebufferW, framebufferH };
	list->RSSetViewports(1, &viewport);
	list->RSSetScissorRects(1, &scissor);

	// Constants survive pipeline changes as long as the root signature stays the same
	list->SetGraphicsRootSignature(m_rootSignature.Get());
	glm::vec2 size(framebufferW, framebufferH);
	list->SetGraphicsRoot32BitConstants(0, 2, glm::value_ptr(size), kViewportOffset);
}

void Dx12LineRenderer::SetProjection(const glm::mat4& proj)
{
	m_context.CommandList()->SetGraphicsRoot32BitConstants(0, 16, glm::value_ptr(proj), 0);
}

void Dx12LineRenderer::Draw(const std::vector<glm::vec2>& points, Primitive primitive, const glm::vec3& color)
{
	if (points.empty()) return;
	ID3D12GraphicsCommandList* list = m_context.CommandList();

	// No line loop in D3D12: a strip that comes back to the first point
	const std::vector<glm::vec2>* vertices = &points;
	if (primitive == Primitive::LineLoop) {
		m_loop.assign(points.begin(), points.end());
		m_loop.push_back(points.front());
		vertices = &m_loop;
	}

	const float colorAndSize[4] = { color.r, color.g, color.b, kPointSize };
	list->SetGraphicsRoot32BitConstants(0, 4, colorAndSize, kColorOffset);

	size_t bytes = vertices->size() * sizeof(glm::vec2);
	D3D12_VERTEX_BUFFER_VIEW view = { m_context.Upload(vertices->data(), bytes), (UINT)bytes, sizeof(glm::vec2) };
	list->IASetVertexBuffers(0, 1, &view);

	UINT count = (UINT)vertices->size();
	if (primitive == Primitive::Points) {
		list->SetPipelineState(m_pointPipeline.Get());
		list->IASetPrimitiveTopology(D3D_PRIMITIVE_TOPOLOGY_TRIANGLESTRIP);
		list->DrawInstanced(4, count, 0, 0);
	}
	else {
		list->SetPipelineState(m_linePipeline.Get());
		list->IASetPrimitiveTopology(primitive == Primitive::Lines ? D3D_PRIMITIVE_TOPOLOGY_LINELIST : D3D_PRIMITIVE_TOPOLOGY_LINESTRIP);
		list->DrawInstanced(count, 1, 0, 0);
	}
}
