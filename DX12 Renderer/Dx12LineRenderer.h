#pragma once
#include "Dx12Context.h"
#include "LineRenderer.h"

class Dx12LineRenderer : public LineRenderer
{
public:
	explicit Dx12LineRenderer(Dx12Context& context) : m_context(context) {}

	void Init();

	void BeginFrame(int framebufferW, int framebufferH) override;
	void SetProjection(const glm::mat4& proj) override;
	void Draw(const std::vector<glm::vec2>& points, Primitive primitive, const glm::vec3& color) override;

private:
	Dx12Context& m_context;
	Microsoft::WRL::ComPtr<ID3D12RootSignature> m_rootSignature;
	Microsoft::WRL::ComPtr<ID3D12PipelineState> m_linePipeline;
	Microsoft::WRL::ComPtr<ID3D12PipelineState> m_pointPipeline;
	std::vector<glm::vec2> m_loop;   // scratch for LineLoop
};
