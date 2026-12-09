import os
import torch
#from .network import network
from .network_light import network



class CostPredictor(object):

    def __init__(self, cfg):   
        
        modelFile = cfg['model_file']
        self.device = torch.device(cfg.get('device', 'cuda'))
        self.dtype = torch.float16 if self.device.type == 'cuda' else torch.float32

        # Predictor
        with torch.no_grad():
            self.network = network()
            self.network.to(self.device) 
            self.network.load_state_dict(torch.load(modelFile, map_location=self.device, weights_only=True))
            self.network.eval()
            self.network.to(dtype=self.dtype)

        # Buffers
        self.features = None


    def updateFeatures(self, patch):
        """
        Update features using CNN part
        """
        with torch.no_grad():
            # Update feature map
            t_map = torch.from_numpy(patch).to(device=self.device, dtype=self.dtype).view(1, 1, patch.shape[0], patch.shape[1])
            t_map = t_map.to(dtype=self.dtype)
            self.features = self.network.CNNpart(t_map).detach()


    def getPathCost(self, features, tarInfo):
        """
        Wrapper for the network FC part
        """
        with torch.no_grad():
            return self.network.FCpart(features.to(dtype=self.dtype), tarInfo.to(dtype=self.dtype))


    def getRisk(self, feature, tarInfo):
        """
        Wrapper for the network getRisk(), which returns risks only
        """
        with torch.no_grad():
            return self.network.getRisk(feature.to(dtype=self.dtype), tarInfo.to(dtype=self.dtype))

    
