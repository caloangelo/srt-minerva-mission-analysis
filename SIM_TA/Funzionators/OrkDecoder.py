
### PRIMA DI UTILIZZARE SCOMPATTARE IL .ork

import xml.etree.ElementTree as ET
import re
import os
import json

# Per rimuovere numeri dalle stringhe (auto 0.051)
def extract_numeric_part(text):
    numeric_part = re.search(r'[\d.]+', text)
    if numeric_part:
        return float(numeric_part.group())
    else:
        return None

# Estrattore della geometria del razzo
def extract_rocket_geometry_recursive(component, component_type=None, component_names=None):
    component_name = component.find('name').text
    # Non date nomi con gli spazi maledizione
    component_name = component_name.replace(" ", "_")
    
    # Se il nome della componente è già presente aggiungo un numero alla fine
    if component_names is not None and component_name in component_names:
        counter = 1
        while f"{component_name}{counter}" in component_names:
            counter += 1
        component_name = f"{component_name}{counter}"
    if component_names is not None:
        component_names.add(component_name)

    component_params = {}

    # Itero in tutte le ramificazioni
    for param in component:
        if param.tag != 'name' and param.tag != 'subcomponents':
            param_name = param.tag
            param_value = param.text.strip() if param.text else ''
            # Converti i valori numerici in float
            try:
                param_value = float(param_value)
            except ValueError:
                # Se non è possibile convertire in float, estrai la parte numerica
                param_value = extract_numeric_part(param_value)
            
            component_params[param_name] = param_value
    
    if component_type:
        component_params['component_type'] = component_type

    # Non dovrebbe servire ma se lo tolgo non itera i sottocomponenti :)
    subcomponents = component.findall('.//subcomponents/*')
    for subcomponent in subcomponents:
        subcomponent_name = subcomponent.find('name').text
        subcomponent_geometry = extract_rocket_geometry_recursive(subcomponent, component_type=subcomponent_name, component_names=component_names)
        # Cambio gli spazi con i _
        subcomponent_name = subcomponent_name.replace(" ", "_")
        component_params[subcomponent_name] = subcomponent_geometry

    return {component_name: component_params}

def extract_rocket_geometry(root):
    rocket_geometry = {}

    # Trova tutti i componenti del razzo
    components = root.findall('.//subcomponents/stage/subcomponents/*')
    component_names = set()  # Per tenere traccia dei nomi delle componenti
    for component in components:
        component_type = component.tag
        component_geometry = extract_rocket_geometry_recursive(component, component_type=component_type, component_names=component_names)
        rocket_geometry.update(component_geometry)

    return rocket_geometry

def create_variables(component_data, prefix=''):
    for key, value in component_data.items():
        if isinstance(value, dict):
            create_variables(value, prefix=f"{prefix}{key}_")
        elif isinstance(value, list):
            for i, item in enumerate(value):
                create_variables(item, prefix=f"{prefix}{key}_{i}_")
        else:
            variable_name = f"{prefix}{key}"
            globals()[variable_name] = value

# Funzione per calcolare lunghezza del razzo
def sum_bodytube_lengths(component):
    total_length = 0
    
    for key, value in component.items():
        if key == 'component_type' and (value == 'bodytube' or value == 'nosecone' or value == 'transition'):
            if 'length' in component:
                total_length += component['length']
        elif isinstance(value, dict):
            total_length += sum_bodytube_lengths(value)
        elif isinstance(value, list):
            for item in value:
                total_length += sum_bodytube_lengths(item)
    
    return total_length

# Funzione per calcolare le posizioni di naso, bodytube e boat-tail
def calculate_component_positions_reverse(component, current_position=0):
    component_positions = {}

    # Calcola la lunghezza totale del razzo
    total_length = sum_bodytube_lengths(component)
    # La posizione del primo componente sarà la lunghezza totale del razzo
    current_position = total_length
    
    for key, value in component.items():
        if 'length' in value and value.get('component_type') in ['bodytube', 'nosecone', 'transition']:
            component_positions[key] = current_position
            current_position -= value['length']
        elif isinstance(value, dict):
            subcomponent_positions = calculate_component_positions_reverse(value, current_position=current_position)
            component_positions.update(subcomponent_positions)
            if 'length' in value:
                current_position = min(subcomponent_positions.values()) - value['length']
    
    return component_positions

# Importa file XML
filepath = os.path.dirname(os.path.realpath(__file__)).replace("\\", "/") + "/"
#print(filepath)

def decode(filename):
    #print(filepath)
    #tree = ET.parse(filepath + filename)
    tree = ET.parse(filepath + "../ork/Roccaraso2024/" + filename)
    root = tree.getroot()

    # Estraggo geometria del razzo
    rocket_geometry = extract_rocket_geometry(root)
    # print("Geometria del razzo:")
    # print(rocket_geometry)
    rocket_components = rocket_geometry
    print(json.dumps(rocket_components, indent=4))

    # Creo le variabili con nomenclatura nomecomponente_eventualenomesottocomponente_eventualenomesottocomponente_parametro
    # Il codice stampa la lista json di componenti, sottocomponenti e parametri stampabili, basta usare i _ come i / in un url
    create_variables(rocket_geometry)

    # Calcolo lunghezza del razzo
    # total_bodytube_length = sum_bodytube_lengths(rocket_geometry)  
    # print("Lunghezza del razzo:", total_bodytube_length)

    # Calcola le posizioni dei componenti partendo dall'ultimo componente
    # La posizione si riferisce alla punta del componente, come fa rocketpy
    component_positions_reverse = calculate_component_positions_reverse(rocket_geometry)

    # Salva le posizioni dei componenti nelle variabili
    for component_name, position in component_positions_reverse.items():
        globals()[f"{component_name}_position"] = position

    # print(Naso_position)
    # print(Corpo1_position)
    # print(Corpo2_position)
    # print(Corpo3_position)
    # print(Transizione_position)
    # print(Corpo3_Pinne_trapezoidali_Pinne_trapezoidali_position)


if __name__ == "__main__":
    decode(filename='Training/accademy_gruppo3.ork')