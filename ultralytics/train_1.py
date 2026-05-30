from ultralytics.nn.modules.block import PSPModule
import torch


x = torch.randn(1, 64, 128, 128)  
psp = PSPModule(64, pool_sizes=(2, 3, 6))
y = psp(x)
print(y.shape) 
